#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: AK8975 三轴磁力计（SPI）驱动模块 / Driver Module for the AK8975 3-axis magnetometer over SPI
depends: []
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>

#include "gpio.hpp"
#include "libxr_def.hpp"
#include "logger.hpp"
#include "message.hpp"
#include "ramfs.hpp"
#include "spi.hpp"
#include "thread.hpp"
#include "timebase.hpp"
#include "transform.hpp"

/**
 * @brief AK8975 三轴磁力计驱动模块，周期读取磁场并发布到 Topic。
 *        Driver Module for the AK8975 3-axis magnetometer; it samples the magnetic field
 *        periodically and publishes it to a Topic.
 */
class AK8975
{
 public:
  /**
   * @brief 构造 AK8975，配置 SPI、校验芯片 ID、触发首次测量并创建采样线程。
   *        Construct AK8975: configure the SPI, check the chip ID, trigger the first
   *        measurement and create the sampling thread.
   *
   * @param spi AK8975 所在的 SPI 总线。
   *            SPI bus of the AK8975.
   * @param cs AK8975 的片选 GPIO（低电平有效）。
   *           Chip-select GPIO of the AK8975 (active low).
   * @param ramfs 接收 `ak8975` 命令的 RamFS。
   *              RamFS that receives the `ak8975` command.
   * @param rotation 传感器坐标系到应用坐标系的四元数 (w, x, y, z)。
   *                 Quaternion (w, x, y, z) from the sensor frame to the application
   *                 frame.
   * @param data_topic_name 发布磁场向量的 Topic 名称。
   *                        Name of the Topic that publishes the magnetic field vector.
   * @param sample_period_ms 两次采样之间的休眠时间，单位 ms。
   *                         Sleep between two samples in ms.
   * @param task_stack_depth 采样线程栈深。
   *                         Stack depth of the sampling thread.
   */
  AK8975(LibXR::SPI& spi, LibXR::GPIO& cs, LibXR::RamFS& ramfs,
         LibXR::Quaternion<float>&& rotation = {1.0f, 0.0f, 0.0f, 0.0f},
         const char* data_topic_name = "ak8975_mag", uint32_t sample_period_ms = 20,
         size_t task_stack_depth = 1024)
      : sample_period_ms_(sample_period_ms),
        topic_(LibXR::Topic::CreateTopic<Eigen::Matrix<float, 3, 1>>(data_topic_name)),
        spi_dev_(spi.RegisterDevice(&cs, false)),
        spi_lock_(LibXR::MakeSync(spi_dev_.Lock)),
        sync_rw_(LibXR::MakeSync(spi_dev_.ReadAndWrite,
                                 std::chrono::milliseconds{SPI_TIMEOUT_MS})),
        rotation_(std::move(rotation)),
        cmd_file_(LibXR::RamFS::CreateFile("ak8975", CommandFunc, this))
  {
    cs.Write(true);
    while (!Init())
    {
      XR_LOG_ERROR("AK8975: Init failed, retrying...");
      LibXR::Thread::Sleep(100);
    }

    ramfs.Add(cmd_file_);

    XR_LOG_PASS("AK8975: Init succeeded.");

    thread_.Create(this, ThreadFunc, "ak8975_thread", task_stack_depth,
                   LibXR::Thread::Priority::HIGH);
  }

  /**
   * @brief 监控回调：最新数据含 NaN 时输出警告日志。
   *        Monitor callback: log a warning when the latest data contains NaN.
   */
  void OnMonitor()
  {
    if (std::isnan(mag_data_.x()) || std::isnan(mag_data_.y()) ||
        std::isnan(mag_data_.z()))
    {
      XR_LOG_WARN("AK8975: NaN data detected.");
    }
  }

  /**
   * @brief 请求硬铁/软铁校准；采样线程在下一轮开始 15 s 的最小最大值记录。
   *        Request a hard-iron / soft-iron calibration; the sampling thread starts a
   *        15 s min/max recording on its next iteration.
   */
  void RequestMagCalibration()
  {
    mag_cali_requested_.store(1U, std::memory_order_release);
  }

 private:
  static constexpr uint32_t SPI_TIMEOUT_MS = 20U;
  static constexpr uint32_t CALI_DURATION_MS = 15000U;
  static constexpr uint8_t REG_WIA = 0x00;
  static constexpr uint8_t REG_HXL = 0x03;
  static constexpr uint8_t REG_ST2 = 0x09;
  static constexpr uint8_t REG_CNTL = 0x0A;
  static constexpr uint8_t ST2_DERR = 0x04;
  static constexpr uint8_t ST2_HOFL = 0x08;

  bool Init()
  {
    {
      auto lock_guard = spi_lock_();
      if (lock_guard.Error() != LibXR::ErrorCode::OK)
      {
        return false;
      }
      const auto cfg_ans =
          spi_dev_.GetBus().SetConfig({.clock_polarity = LibXR::SPI::ClockPolarity::HIGH,
                                       .clock_phase = LibXR::SPI::ClockPhase::EDGE_2,
                                       .prescaler = LibXR::SPI::Prescaler::DIV_4});
      if (cfg_ans != LibXR::ErrorCode::OK)
      {
        return false;
      }
    }

    bool id_ok = false;
    chip_id_ = ReadReg(REG_WIA, &id_ok);
    if (!id_ok || chip_id_ != 0x48U)
    {
      return false;
    }

    return TriggerMeasurement();
  }

  bool WriteReg(uint8_t reg, uint8_t value)
  {
    const uint8_t tx[2] = {static_cast<uint8_t>(reg & 0x7FU), value};
    return sync_rw_(LibXR::RawData{}, LibXR::ConstRawData(tx, sizeof(tx))) ==
           LibXR::ErrorCode::OK;
  }

  uint8_t ReadReg(uint8_t reg, bool* ok = nullptr)
  {
    uint8_t value = 0;
    const bool success = ReadRegs(reg, &value, 1U);
    if (ok != nullptr)
    {
      *ok = success;
    }
    return success ? value : 0U;
  }

  bool ReadRegs(uint8_t reg, uint8_t* data, size_t size)
  {
    if (data == nullptr || size == 0U || size + 1U > sizeof(tx_buf_))
    {
      return false;
    }
    std::memset(tx_buf_, 0, size + 1U);
    tx_buf_[0] = static_cast<uint8_t>(reg | 0x80U);
    const auto ans = sync_rw_(LibXR::RawData(rx_buf_, size + 1U),
                              LibXR::ConstRawData(tx_buf_, size + 1U));
    if (ans != LibXR::ErrorCode::OK)
    {
      return false;
    }
    std::memcpy(data, rx_buf_ + 1U, size);
    return true;
  }

  bool TriggerMeasurement() { return WriteReg(REG_CNTL, 0x01); }

  void BeginCalibration()
  {
    calibrating_ = true;
    cali_start_ms_ = LibXR::Timebase::GetMilliseconds();
    cali_min_.fill(1.0e9f);
    cali_max_.fill(-1.0e9f);
    XR_LOG_PASS("AK8975: Mag calibration started.");
  }

  bool Update()
  {
    uint8_t raw[7] = {0};
    if (!ReadRegs(REG_HXL, raw, sizeof(raw)) || (raw[6] & (ST2_DERR | ST2_HOFL)) != 0U)
    {
      (void)TriggerMeasurement();
      return false;
    }

    int16_t tmp_x = static_cast<int16_t>((static_cast<uint16_t>(raw[1]) << 8) | raw[0]);
    int16_t tmp_y = static_cast<int16_t>((static_cast<uint16_t>(raw[3]) << 8) | raw[2]);
    int16_t tmp_z = static_cast<int16_t>((static_cast<uint16_t>(raw[5]) << 8) | raw[4]);

    Eigen::Matrix<float, 3, 1> mapped;
    mapped << static_cast<float>(-tmp_x), static_cast<float>(tmp_y),
        static_cast<float>(-tmp_z);
    if (calibrating_)
    {
      for (int i = 0; i < 3; ++i)
      {
        cali_min_[i] = std::min(cali_min_[i], mapped[i]);
        cali_max_[i] = std::max(cali_max_[i], mapped[i]);
      }

      if ((LibXR::Timebase::GetMilliseconds() - cali_start_ms_).ToMillisecond() >=
          CALI_DURATION_MS)
      {
        Eigen::Matrix<float, 3, 1> range;
        range << (cali_max_[0] - cali_min_[0]), (cali_max_[1] - cali_min_[1]),
            (cali_max_[2] - cali_min_[2]);
        const float avg_radius = (range[0] + range[1] + range[2]) / 3.0f;
        for (int i = 0; i < 3; ++i)
        {
          offset_[i] = (cali_max_[i] + cali_min_[i]) * 0.5f;
          scale_[i] = range[i] > 1.0f ? avg_radius / range[i] : 1.0f;
        }
        calibrating_ = false;
        XR_LOG_PASS("AK8975: Mag calibration finished.");
      }
    }

    mapped -= offset_;
    mapped[0] *= scale_[0];
    mapped[1] *= scale_[1];
    mapped[2] *= scale_[2];
    mag_data_ = rotation_ * mapped;

    (void)TriggerMeasurement();
    return true;
  }

  void CheckCalibrationRequest()
  {
    if (mag_cali_requested_.exchange(0U, std::memory_order_acq_rel) != 0U)
    {
      BeginCalibration();
    }
  }

  static void ThreadFunc(AK8975* ak8975)
  {
    bool read_failed = false;
    while (true)
    {
      ak8975->CheckCalibrationRequest();
      if (ak8975->Update())
      {
        read_failed = false;
        ak8975->topic_.Publish(ak8975->mag_data_);
      }
      else if (!read_failed)
      {
        read_failed = true;
        XR_LOG_WARN("AK8975: SPI read failed.");
      }
      LibXR::Thread::Sleep(ak8975->sample_period_ms_);
    }
  }

  static int CommandFunc(AK8975* ak8975, int argc, char** argv)
  {
    if (argc == 1)
    {
      LibXR::STDIO::Printf<"Usage:\r\n">();
      LibXR::STDIO::Printf<
          "  show [time_ms] [interval_ms] - Print magnetometer data periodically.\r\n">();
      return 0;
    }

    if (argc == 4 && std::strcmp(argv[1], "show") == 0)
    {
      int time_ms = std::atoi(argv[2]);
      int interval_ms = std::atoi(argv[3]);
      interval_ms = std::clamp(interval_ms, 10, 1000);

      while (time_ms > 0)
      {
        LibXR::STDIO::Printf<"AK8975: x=%f y=%f z=%f\r\n">(
            ak8975->mag_data_.x(), ak8975->mag_data_.y(), ak8975->mag_data_.z());
        LibXR::Thread::Sleep(interval_ms);
        time_ms -= interval_ms;
      }
      return 0;
    }

    LibXR::STDIO::Printf<"Error: Invalid arguments.\r\n">();
    return -1;
  }

  uint32_t sample_period_ms_ = 20;
  uint8_t chip_id_ = 0;
  Eigen::Matrix<float, 3, 1> mag_data_ = Eigen::Matrix<float, 3, 1>(0.0f, 0.0f, 0.0f);
  LibXR::Topic topic_;
  LibXR::SPIDevice spi_dev_;
  LibXR::Sync<&LibXR::BusDevice::Lock> spi_lock_;
  LibXR::SyncTimed<&LibXR::SPIDevice::ReadAndWrite> sync_rw_;
  uint8_t tx_buf_[8] = {};
  uint8_t rx_buf_[8] = {};
  LibXR::Quaternion<float> rotation_;
  bool calibrating_ = false;
  std::atomic<uint32_t> mag_cali_requested_{0U};
  LibXR::MillisecondTimestamp cali_start_ms_{};
  std::array<float, 3> cali_min_ = {1.0e9f, 1.0e9f, 1.0e9f};
  std::array<float, 3> cali_max_ = {-1.0e9f, -1.0e9f, -1.0e9f};
  Eigen::Matrix<float, 3, 1> offset_ = Eigen::Matrix<float, 3, 1>(0.0f, 0.0f, 0.0f);
  Eigen::Matrix<float, 3, 1> scale_ = Eigen::Matrix<float, 3, 1>(1.0f, 1.0f, 1.0f);
  LibXR::RamFS::File cmd_file_;
  LibXR::Thread thread_;
};
