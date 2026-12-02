#pragma once

#include <cstring>
#include <numbers>
#include <bit>
#include "bus.hpp"
#include "calibration/Calibration.hpp"
#include "vqf.hpp"
#include "recursive_linear_regression.hpp"
#include "globals.hpp"
#if !IMUCAL_RECORDING
#include CALIBRATION_HEADER
#endif

namespace zt
{

inline VQFParams get_vqf_params()
{
  VQFParams p;
  //TODO
  /*p.tauAcc                       = g_this_tracker_vqfparams_override.tauAcc;
  p.biasForgettingTime           = g_this_tracker_vqfparams_override.biasForgettingTime;
  p.biasClip                     = g_this_tracker_vqfparams_override.biasClip;
  p.biasSigmaMotion              = g_this_tracker_vqfparams_override.biasSigmaMotion;
  p.biasVerticalForgettingFactor = g_this_tracker_vqfparams_override.biasVerticalForgettingFactor;
  p.biasSigmaRest                = g_this_tracker_vqfparams_override.biasSigmaRest;
  p.restMinT                     = g_this_tracker_vqfparams_override.restMinT;
  p.restFilterTau                = g_this_tracker_vqfparams_override.restFilterTau;
  p.restThGyr                    = g_this_tracker_vqfparams_override.restThGyr;
  p.restThAcc                    = g_this_tracker_vqfparams_override.restThAcc;*/

  p.tauAcc = 4.337983;
  p.biasSigmaInit = 3.219453;
  p.biasForgettingTime = 136.579346;
  p.biasClip = 5.0;
  p.biasSigmaMotion = 0.348501;
  p.biasVerticalForgettingFactor = 0.007056;
  p.biasSigmaRest = 0.063616;
  p.restMinT = 2.586910;
  p.restFilterTau = 1.114532;
  p.restThGyr = 1.399189;
  p.restThAcc = 1.418598;

  return p;
}

class LSM6DSR
{
  Bus m_bus;
#if !IMUCAL_RECORDING
  VQF m_vqf{get_vqf_params(), g_this_tracker_calibration.get_dts()};
#endif
  RecursiveLinearRegression m_rls;

  enum ODR : std::uint8_t
  {
    ODR_208HZ = 0b0101
  };

  enum FifoMode : std::uint8_t
  {
    FIFO_MODE_CONTINUOUS = 0b110
  };

  enum FSXL : std::uint8_t
  {
    FS_4G = 0b10
  };

  enum FSG : std::uint8_t
  {
    FS_1000DPS = 0b10
  };

  enum FifoSensorTag : std::uint8_t
  {
    FIFO_SENSOR_TAG_GYR = 0x01,
    FIFO_SENSOR_TAG_ACC = 0x02
  };

  struct RegFifoCtrl3
  {
    static constexpr std::uint8_t addr = 0x09;

    ODR bdr_xl : 4;
    ODR bdr_gy : 4;
  };
  static_assert(sizeof(RegFifoCtrl3) == 1);

  struct RegFifoCtrl4
  {
    static constexpr std::uint8_t addr = 0x0A;

    FifoMode     fifo_mode    : 3;
    std::uint8_t zero         : 1;
    std::uint8_t odr_t_batch  : 2;
    std::uint8_t dec_ts_batch : 2;
  };
  static_assert(sizeof(RegFifoCtrl4) == 1);

  struct RegCtrl1XL
  {
    static constexpr std::uint8_t addr = 0x10;

    std::uint8_t zero        : 1;
    std::uint8_t lpf2_xl_en  : 1;
    FSXL         fs_xl       : 2;
    ODR          odr_xl      : 4;
  };
  static_assert(sizeof(RegCtrl1XL) == 1);

  struct RegCtrl2G
  {
    static constexpr std::uint8_t addr = 0x11;

    std::uint8_t fs_4000     : 1;
    std::uint8_t fs_125      : 1;
    FSG          fs_g        : 2;
    ODR          odr_g       : 4;
  };
  static_assert(sizeof(RegCtrl2G) == 1);

  struct RegCtrl3C
  {
    static constexpr std::uint8_t addr = 0x12;

    std::uint8_t sw_reset    : 1;
    std::uint8_t zero        : 1;
    std::uint8_t if_inc      : 1;
    std::uint8_t sim         : 1;
    std::uint8_t pp_od       : 1;
    std::uint8_t h_lactive   : 1;
    std::uint8_t bdu         : 1;
    std::uint8_t boot        : 1;
  };
  static_assert(sizeof(RegCtrl3C) == 1);

  struct RegFifoStatus
  {
    static constexpr std::uint8_t addr = 0x3A;

    std::uint8_t count;
  };
  static_assert(sizeof(RegFifoStatus) == 1);

  struct FifoTag
  {
    std::uint8_t  parity     : 1;
    std::uint8_t  timeslot   : 2;
    FifoSensorTag sensor_tag : 5;
  };
  static_assert(sizeof(FifoTag) == 1);

  struct RegTemp
  {
    static constexpr std::uint8_t addr = 0x20;

    std::int16_t temp;
  };
  static_assert(sizeof(RegTemp) == 2);

  struct Sample
  {
    std::uint32_t number;
    int16_t gyr[3];
    int16_t acc[3];
    real_t temp;
    double dt;
  };

  Sample m_sample{};

  static constexpr std::uint8_t FIFO_ADDR = 0x78;
  static constexpr std::uint8_t FIFO_MAX_COUNT = 255;
  static constexpr std::uint8_t FIFO_FULL_ENTRY_SIZE = 7;

  char m_fifo_buf[FIFO_MAX_COUNT * FIFO_FULL_ENTRY_SIZE];

  template<typename T>
  T read_reg()
  {
    return m_bus.read<T>(T::addr);
  }

  template<typename T>
  void write_reg(T reg)
  {
    m_bus.write<T>(T::addr, reg);
  }

  std::uint8_t fifo_wait_samples()
  {
    std::uint8_t count;
    do
    {
      count = read_reg<RegFifoStatus>().count;
    }
    while(count == 0 || count % 2 != 0);

    return count;
  }

public:
  void begin(std::uint8_t addr, Pin sda, Pin scl, std::uint32_t freq)
  {
    m_bus.begin(addr, sda, scl, freq);

    //Reboot IMU
    write_reg<RegCtrl3C>({.sw_reset = 1});
    delay(20);

    //Configure
    write_reg<RegCtrl1XL>({.fs_xl = FS_4G, .odr_xl = ODR_208HZ});
    write_reg<RegCtrl2G>({.fs_g = FS_1000DPS, .odr_g = ODR_208HZ});
    write_reg<RegCtrl3C>({.if_inc = 1, .bdu = 1});
    write_reg<RegFifoCtrl3>({.bdr_xl = ODR_208HZ, .bdr_gy = ODR_208HZ});
    write_reg<RegFifoCtrl4>({.fifo_mode = FIFO_MODE_CONTINUOUS});
  }

  void update()
  {
    const std::uint8_t count = fifo_wait_samples();
    const double t = g_timer.now();
    m_sample.number += count / 2;
    m_rls.update(m_sample.number, t);

    m_bus.read(FIFO_ADDR, m_fifo_buf, FIFO_FULL_ENTRY_SIZE*count);

    real_t temp = 25.0 + real_t(read_reg<RegTemp>().temp) / 256.0;
    real_t temp_velocity = (temp - m_sample.temp) / count;

    double dt = m_rls.slope();
    double dt_velocity = (dt - m_sample.dt) / count;

    for(std::uint8_t i = 0; i != count;)
    {
      bool has_gyr = false, has_acc = false;
      std::uint8_t timeslot_gyr, timeslot_acc;
      for(std::uint8_t j = 0; j != 2; ++j)
      {
        FifoTag tag;
        std::memcpy(&tag, &m_fifo_buf[(i+j)*FIFO_FULL_ENTRY_SIZE], 1);

        ERROR_CHECK(
          std::popcount(*reinterpret_cast<std::uint8_t*>(&tag)) % 2 == 0,
          "[LSM6DSR] Damaged FIFO Tag");

        switch(tag.sensor_tag)
        {
          case FIFO_SENSOR_TAG_GYR:
            has_gyr = true;
            timeslot_gyr = tag.timeslot;
            std::memcpy(m_sample.gyr, &m_fifo_buf[(i+j)*FIFO_FULL_ENTRY_SIZE+1], sizeof(m_sample.gyr));
            break;
          case FIFO_SENSOR_TAG_ACC:
            has_acc = true;
            timeslot_acc = tag.timeslot;
            std::memcpy(m_sample.acc, &m_fifo_buf[(i+j)*FIFO_FULL_ENTRY_SIZE+1], sizeof(m_sample.acc));
            break;

          default: ERROR_CHECK(false, "[LSM6DSR] Unknown FIFO entry");
        }
      }

      ERROR_CHECK(has_gyr, "[LSM6DSR] FIFO timeslot does not have gyroscope");
      ERROR_CHECK(has_acc, "[LSM6DSR] FIFO timeslot does not have accelerometer");
      ERROR_CHECK(timeslot_gyr == timeslot_acc, "[LSM6DSR] FIFO timeslot_gyr != timeslot_acc");

      i += 2;

    #if !IMUCAL_RECORDING
      const CalibratedSample calib =
        g_this_tracker_calibration.apply(
          {real_t(m_sample.gyr[0]), real_t(m_sample.gyr[1]), real_t(m_sample.gyr[2])},
          {real_t(m_sample.acc[0]), real_t(m_sample.acc[1]), real_t(m_sample.acc[2])},
          m_sample.temp + temp_velocity*i);

      m_vqf.update(calib.gyr, calib.acc, m_sample.dt + dt_velocity*i);
    #endif
    }

    m_sample.temp = temp;
    m_sample.dt = dt;
  }

#if !IMUCAL_RECORDING
  std::uint32_t read_quat(vqf_real_t q[4])
  {
    m_vqf.getQuat6D(q);

    return m_sample.number;
  }
#endif
};

} //namespace zt
