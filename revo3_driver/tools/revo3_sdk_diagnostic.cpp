#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

#include <revo3/revo3.hpp>

namespace
{

struct Options
{
  std::string port{"/dev/ttyUSB0"};
  std::uint8_t slave_id{127};
  std::uint32_t baudrate{5000000};
};

void print_usage(const char * program)
{
  std::cout << "Usage: " << program
            << " [--port DEVICE] [--slave-id ID] [--baudrate BPS]\n";
}

Options parse_options(int argc, char ** argv)
{
  Options options{};
  for (int index = 1; index < argc; ++index)
  {
    const std::string argument = argv[index];
    if (argument == "--help" || argument == "-h")
    {
      print_usage(argv[0]);
      std::exit(EXIT_SUCCESS);
    }
    if (index + 1 >= argc)
    {
      throw std::invalid_argument("missing value for " + argument);
    }
    const std::string value = argv[++index];
    if (argument == "--port")
    {
      options.port = value;
    }
    else if (argument == "--slave-id")
    {
      const auto parsed = std::stoul(value);
      if (parsed == 0 || parsed > 247)
      {
        throw std::invalid_argument("slave ID must be in range 1..247");
      }
      options.slave_id = static_cast<std::uint8_t>(parsed);
    }
    else if (argument == "--baudrate")
    {
      const auto parsed = std::stoul(value);
      if (parsed == 0 || parsed > UINT32_MAX)
      {
        throw std::invalid_argument("baudrate must be in range 1..UINT32_MAX");
      }
      options.baudrate = static_cast<std::uint32_t>(parsed);
    }
    else
    {
      throw std::invalid_argument("unknown argument: " + argument);
    }
  }
  return options;
}

void print_sdk_error(const char * operation, const revo3::SdkError & error)
{
  std::cerr << "[FAIL] " << operation << ": " << error.what()
            << " code=" << static_cast<std::uint32_t>(error.code())
            << " effect=" << static_cast<std::uint32_t>(error.operation_effect())
            << " recovery=" << static_cast<std::uint32_t>(error.recovery_requirement())
            << " retryable=" << (error.retryable() ? "true" : "false")
            << " low_level_cause=" << (error.low_level_cause() ? *error.low_level_cause() : "<none>");
  if (error.low_level_cause())
  {
    std::cerr << " cause=" << *error.low_level_cause();
  }
  std::cerr << '\n';
}

}  // namespace

int main(int argc, char ** argv)
{
  try
  {
    const auto options = parse_options(argc, argv);
    revo3::init_logging(LOG_LEVEL_TRACE);

    const auto version = revo3::api_version();
    std::cout << "SDK version=" << version.version << " api=" << version.encoded
              << " semantic=" << version.major << '.' << version.minor << '.'
              << version.patch << '\n';

    revo3::DiscoveryOptions discovery{};
    discovery.scan_all = false;
    discovery.port = options.port;
    discovery.protocol = revo3::ProtocolType::Modbus;
    discovery.slave_id = options.slave_id;
    discovery.modbus_baudrate = options.baudrate;
    discovery.broadcast = true;

    std::cout << "Connecting: port=" << discovery.port
              << " slave_id=" << static_cast<unsigned>(discovery.slave_id)
              << " baudrate=" << discovery.modbus_baudrate << '\n';

    revo3::Manager manager;
    auto hand = manager.connect_auto(discovery);
    unsigned failures = 0;

    try
    {
      const auto info = hand.refresh_device_info();
      std::cout << "[ OK ] device_info: model=" << static_cast<unsigned>(info.model)
                << " side=" << static_cast<unsigned>(info.hand_side)
                << " sn=" << info.serial_number
                << " motor_serials=" << info.motor_serial_numbers.size()
                << " touch_serials=" << info.touch_serial_numbers.size() << '\n';
    }
    catch (const revo3::SdkError & error)
    {
      ++failures;
      print_sdk_error("refresh_device_info", error);
    }

    try
    {
      const auto firmware = hand.refresh_firmware_info();
      std::cout << "[ OK ] firmware_info: controller="
                << firmware.controller_firmware_version
                << " motor_versions=" << firmware.motor_firmware_versions.size()
                << " touch_versions=" << firmware.touch_firmware_versions.size() << '\n';
    }
    catch (const revo3::SdkError & error)
    {
      ++failures;
      print_sdk_error("refresh_firmware_info", error);
    }

    try
    {
      const auto layout = hand.joint_layout();
      if (!layout)
      {
        ++failures;
        std::cerr << "[FAIL] joint_layout: unavailable\n";
      }
      else
      {
        std::cout << "[ OK ] joint_layout: id=" << layout->layout_id
                  << " version=" << layout->version
                  << " joints=" << layout->joint_count << '\n';
      }
    }
    catch (const revo3::SdkError & error)
    {
      ++failures;
      print_sdk_error("joint_layout", error);
    }

    try
    {
      const auto config = hand.config().snapshot();
      std::cout << "[ OK ] device_config: touch_screen_enabled="
                << (config.touch_screen_enabled ? "true" : "false") << '\n';
    }
    catch (const revo3::SdkError & error)
    {
      ++failures;
      print_sdk_error("device_config", error);
    }

    // Each operation is independent: a missing TouchLayout must not prevent
    // the state snapshot test from exposing its exact Modbus request.
    try
    {
      const auto layout = hand.touch().layout();
      std::cout << "[ OK ] touch_layout: modules=" << layout.modules.size()
                << " regions=" << layout.regions.size() << '\n';
      for (const auto & module : layout.modules)
      {
        std::cout << "       module=" << module.module_id
                  << " region=" << static_cast<unsigned>(module.region)
                  << " index=" << static_cast<unsigned>(module.region_index)
                  << " points=" << module.point_count
                  << " layout_id=" << module.layout_id << '\n';
        if ((module.layout_id.rfind("mt_", 0) == 0 ||
          module.layout_id.rfind("mx_", 0) == 0) && module.point_count == 0)
        {
          ++failures;
          std::cerr << "[FAIL] touch_layout: module=" << module.module_id
                    << " declares a point array with zero points\n";
        }
      }
    }
    catch (const revo3::SdkError & error)
    {
      ++failures;
      print_sdk_error("touch_layout", error);
    }

    try
    {
      const auto mask = hand.touch().enabled_mask();
      std::cout << "[ OK ] touch_enabled_mask: 0x" << std::hex << mask
                << std::dec << '\n';
    }
    catch (const revo3::SdkError & error)
    {
      ++failures;
      print_sdk_error("touch_enabled_mask", error);
    }

    try
    {
      const auto frame = hand.touch().snapshot();
      std::cout << "[ OK ] touch_snapshot: sequence=" << frame.sequence
                << " modules=" << frame.modules.size() << '\n';
      for (const auto & module : frame.modules)
      {
        std::cout << "       module=" << module.module_id
                  << " layout_id=" << module.layout_id
                  << " sampled_points=" << module.points.size() << '\n';
      }
    }
    catch (const revo3::SdkError & error)
    {
      ++failures;
      print_sdk_error("touch_snapshot", error);
    }

    try
    {
      const auto state = hand.state().snapshot();
      std::cout << "[ OK ] state_snapshot: first_position_deg="
                << state.motors.positions_deg[0]
                << " first_velocity_rpm=" << state.motors.velocities_rpm[0]
                << " first_current_ma=" << state.motors.currents_ma[0] << '\n';
    }
    catch (const revo3::SdkError & error)
    {
      ++failures;
      print_sdk_error("state_snapshot", error);
    }

    hand.close();
    std::cout << "Diagnostic complete: failures=" << failures << '\n';
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
  }
  catch (const revo3::SdkError & error)
  {
    print_sdk_error("connect/setup", error);
  }
  catch (const std::exception & error)
  {
    std::cerr << "[FAIL] argument/setup: " << error.what() << '\n';
  }
  return EXIT_FAILURE;
}
