#include <revo3/revo3.hpp>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

int main(int argc, char **argv) {
  using namespace std::chrono_literals;

  try {
    revo3::init_logging(LOG_LEVEL_TRACE);

    const auto sdk_version = revo3::api_version();
    std::printf("SDK version: %s (API %u)\n", sdk_version.version.c_str(),
                sdk_version.encoded);

    revo3::DiscoveryOptions discovery;
    bool test_tare = false;
    for (int index = 1; index < argc; ++index) {
      if (std::strcmp(argv[index], "--test-tare") == 0) {
        test_tare = true;
      } else {
        discovery.port = argv[index];
      }
    }

    std::printf("=================================================================\n");
    std::printf("        Revo3 C++ SDK MT/MX Main-Link Touch Diagnostic           \n");
    std::printf("=================================================================\n");

    revo3::Manager manager;
    auto hand = manager.connect_auto(discovery);
    const auto info = hand.device_info();
    std::printf("[OK] Connected to %s (Model: %u)\n", info.serial_number.c_str(),
                static_cast<unsigned>(info.model));

    auto touch = hand.touch();
    const auto active_layout = touch.layout();
    bool has_mt = false;
    for (const auto &module : active_layout.modules) {
      const bool is_mt = module.layout_id.rfind("mt_", 0) == 0;
      const bool is_mx = module.layout_id.rfind("mx_", 0) == 0;
      if (!is_mt && !is_mx) {
        std::fprintf(stderr,
                     "Unsupported main-link module ID=%u layout=%s; expected mt_*/mx_*\n",
                     module.module_id, module.layout_id.c_str());
        return 1;
      }
      has_mt = has_mt || is_mt;
      std::printf("  ID=%2u region=%u index=%u layout=%-20s points=%u\n",
                  module.module_id, static_cast<unsigned>(module.region),
                  module.region_index, module.layout_id.c_str(), module.point_count);
    }

    if (has_mt) {
      touch.set_read_mode(revo3::TouchReadMode::PointArray);
    }
    for (const auto &module : active_layout.modules) {
      touch.set_value_mode(revo3::TouchValueMode::Force,
                           static_cast<int>(module.module_id));
    }
    std::printf("[OK] Using detected layout with %zu modules, %zu regions\n",
                active_layout.modules.size(), active_layout.regions.size());

    // 2. Query Enabled Mask
    std::printf("\n--- 2. Querying Touch Module Enabled Mask ---\n");
    const auto mask = touch.enabled_mask();
    std::printf("[OK] Enabled Mask: 0x%04X\n", mask);

    // 3. Read 3 Snapshots
    std::printf("\n--- 3. Reading 3 MT/MX Touch Snapshots ---\n");
    for (int frame_idx = 1; frame_idx <= 3; ++frame_idx) {
      const auto frame = touch.snapshot();
      std::printf("[Snapshot #%02d] Sequence: %llu, Modules: %zu\n", frame_idx,
                  static_cast<unsigned long long>(frame.sequence),
                  frame.modules.size());
      for (const auto &m : frame.modules) {
        uint16_t peak = 0;
        uint64_t force_z_mn = 0;
        for (const auto point_mn : m.points) {
          if (point_mn > peak) peak = point_mn;
          force_z_mn += point_mn;
        }
        std::printf("  [Mod %2u %-20s] Pts=%3zu | Peak=%5u mN | ForceZ=%llu mN\n",
                    m.module_id, m.layout_id.c_str(), m.points.size(), peak,
                    static_cast<unsigned long long>(force_z_mn));
      }
      std::this_thread::sleep_for(50ms);
    }

    // 4. Touch Pull Subscription (20 frames @ 20ms)
    std::printf("\n--- 4. Testing Touch Pull Subscription (20 frames @ 20ms) ---\n");
    auto subscription = touch.subscribe(20ms);
    for (int i = 1; i <= 20; ++i) {
      const auto frame = subscription.next();
      if (i == 1 || i == 10 || i == 20) {
        std::printf("  [Sub Frame #%02d] Seq=%llu, Total Modules=%zu\n", i,
                    static_cast<unsigned long long>(frame.sequence),
                    frame.modules.size());
      }
    }
    subscription.close();
    std::printf("[OK] Subscription closed successfully.\n");

    // 5. Zero / Tare (explicit opt-in because this changes calibration state)
    if (test_tare) {
      std::printf("\n--- 5. Testing Zero / Tare ---\n");
      touch.tare();
      std::printf("[OK] Global tare sent successfully.\n");
      std::this_thread::sleep_for(100ms);
    } else {
      std::printf("\n--- 5. Zero / Tare skipped (pass --test-tare to enable) ---\n");
    }

    const auto stats = hand.statistics();
    std::printf("\n--- 6. Runtime Statistics ---\n");
    std::printf("  Touch reads:       %llu\n", static_cast<unsigned long long>(stats.touch_reads));
    std::printf("  Failed operations: %llu\n", static_cast<unsigned long long>(stats.failed_operations));

    std::printf("\n=================================================================\n");
    std::printf("       [SUCCESS] Revo3 MT/MX Touch Verification Completed!       \n");
    std::printf("=================================================================\n");
    return 0;
  } catch (const revo3::SdkError &error) {
    std::fprintf(stderr,
                 "Revo3 error: %s | code=%u effect=%u recovery=%u retryable=%s",
                 error.what(), static_cast<unsigned>(error.code()),
                 static_cast<unsigned>(error.operation_effect()),
                 static_cast<unsigned>(error.recovery_requirement()),
                 error.retryable() ? "true" : "false");
    if (error.low_level_cause()) {
      std::fprintf(stderr, " | cause=%s", error.low_level_cause()->c_str());
    }
    std::fprintf(stderr, "\n");
    return 1;
  } catch (const std::exception &error) {
    std::fprintf(stderr, "Error: %s\n", error.what());
    return 1;
  }
}