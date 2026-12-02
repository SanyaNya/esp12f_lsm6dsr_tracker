#include <Arduino.h>
#include "user_config.hpp"
#include "lsm6dsr.hpp"
#include "wifi.hpp"
#include "protocol.hpp"
#include "server_discovery.hpp"
#include "packet_sender.hpp"
#include "globals.hpp"

namespace
{
zt::LSM6DSR g_imu;
zt::PacketSender<zt::RotationPacket> g_packet_sender;
#if IMUCAL_RECORDING
zt::RotationPacket g_packet{};
#endif
}

void setup()
{
  zt::g_logger.begin();

  pinMode(LED_BUILTIN, OUTPUT);

  zt::wifi_init();
  zt::g_logger.println("Connected to WiFi!");

  ip_addr_t server_ip = zt::server_discovery();
  zt::g_logger.println("Connected to the server!");

  g_packet_sender.begin(server_ip);
  zt::g_logger.println("Packet sender initialized!");

  g_imu.begin(IMU_I2C_ADDRESS, PIN_IMU_SDA, PIN_IMU_SCL, I2C_SPEED);
  zt::g_logger.println("IMU initialized!");

  zt::g_logger.println("Init complete!");
}

void loop()
{
  #if !IMUCAL_RECORDING
  g_imu.update();
  vqf_real_t q[4];
  const std::uint32_t pn = g_imu.read_quat(q);

  g_packet_sender.send(
  {
    .packet_type_padding = 0,
    .packet_type = PACKET_TYPE_ROTATION,
    .packet_number = pn,
    .x = float(q[1]), .y = float(q[2]), .z = float(q[3]), .w = float(q[0])
  });
  #else
  if(g_imu.data_ready())
  {
    const std::uint32_t cycles = ESP.getCycleCount();
    const auto sample = g_imu.read_sample_with_temp();

    const std::uint32_t subpacket_idx = g_packet.packet_number % 4;

    ++g_packet.packet_number;

    g_packet.timestamp_cycles[subpacket_idx] = cycles;

    g_packet.temp[subpacket_idx] = sample.temp;

    g_packet.gyr[subpacket_idx][0] = sample.gyr[0];
    g_packet.gyr[subpacket_idx][1] = sample.gyr[1];
    g_packet.gyr[subpacket_idx][2] = sample.gyr[2];

    g_packet.acc[subpacket_idx][0] = sample.acc[0];
    g_packet.acc[subpacket_idx][1] = sample.acc[1];
    g_packet.acc[subpacket_idx][2] = sample.acc[2];

    if(subpacket_idx+1 == 4)
      g_packet_sender.send(g_packet);
  }
  #endif
}
