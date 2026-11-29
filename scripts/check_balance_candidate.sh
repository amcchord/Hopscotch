#!/usr/bin/env bash
set -euo pipefail
PROJECT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
cd "$PROJECT_DIR"
mkdir -p output
PYTHON_BIN=python3
if [ -x .venv/bin/python ]; then PYTHON_BIN=.venv/bin/python; fi
# Bluetooth link: shared protocol, RC source arbitration, robot session, boot health, emulator.
clang++ -std=c++17 -Wall -Wextra -Werror -Ilib/hoplink/src tests/test_hoplink_native.cpp -o output/test_hoplink_native
output/test_hoplink_native
clang++ -std=c++17 -Wall -Wextra -Werror -pthread -Isrc -Ilib/hoplink/src tests/test_rc_source.cpp -o output/test_rc_source
output/test_rc_source
clang++ -std=c++17 -Wall -Wextra -Werror -Isrc -Ilib/hoplink/src tests/test_link_session.cpp src/link_session.cpp -o output/test_link_session
output/test_link_session
clang++ -std=c++17 -Wall -Wextra -Werror -Isrc tests/test_boot_health.cpp -o output/test_boot_health
output/test_boot_health
clang++ -std=c++17 -O1 -Wall -Wextra -Werror -Isrc -Ilib/hoplink/src tests/link_emulator.cpp src/link_session.cpp -o output/link_emulator
clang++ -std=c++17 -Wall -Wextra -Werror -Itests/stubs -Isrc tests/test_balance_native.cpp -o output/test_balance_native
output/test_balance_native
clang++ -std=c++17 -Wall -Wextra -Werror -Isrc tests/test_balance_tip_up.cpp -o output/test_balance_tip_up
output/test_balance_tip_up
clang++ -std=c++17 -Wall -Wextra -Werror -Itests/stubs -Isrc tests/test_startup_recovery.cpp -o output/test_startup_recovery
output/test_startup_recovery
clang++ -std=c++17 -Wall -Wextra -Werror -Itests/stubs -Isrc tests/test_balance_pilot.cpp -o output/test_balance_pilot
output/test_balance_pilot
clang++ -std=c++17 -Wall -Wextra -Werror -Itests/stubs -Isrc tests/test_balance_drive.cpp -o output/test_balance_drive
output/test_balance_drive
clang++ -std=c++17 -Wall -Wextra -Werror -Itests/stubs -Isrc tests/test_motor_setup.cpp src/motor_manager.cpp -o output/test_motor_setup
output/test_motor_setup
clang++ -std=c++17 -Wall -Wextra -Werror -Itests/stubs -Isrc tests/test_crsf_native.cpp src/crsf.cpp -o output/test_crsf_native
output/test_crsf_native
clang++ -std=c++17 -Wall -Wextra -Werror -Wno-unused-parameter -Itests/stubs -Isrc tests/test_motor_feedback.cpp src/robstride.cpp src/motor_manager.cpp -o output/test_motor_feedback
output/test_motor_feedback
clang++ -std=c++17 -Wall -Wextra -Werror -Wno-unused-parameter -Itests/stubs -Isrc tests/test_ground_drive.cpp src/drive_controller.cpp src/robstride.cpp src/motor_manager.cpp -o output/test_ground_drive
output/test_ground_drive
clang++ -std=c++17 -Wall -Wextra -Werror -Isrc tests/test_balance_lower.cpp -o output/test_balance_lower
output/test_balance_lower
clang++ -std=c++17 -Wall -Wextra -Werror -Isrc tests/test_balance_floor_home.cpp -o output/test_balance_floor_home
output/test_balance_floor_home
# GX12 control scheme: posture state machine (SA/SD) and macro buttons/sequences.
clang++ -std=c++17 -Wall -Wextra -Werror -Isrc tests/test_macros.cpp -o output/test_macros
output/test_macros
clang++ -std=c++17 -Wall -Wextra -Werror -Isrc tests/test_posture.cpp -o output/test_posture
output/test_posture
clang++ -std=c++17 -Wall -Wextra -Werror -pthread -Isrc tests/test_network_safety.cpp -o output/test_network_safety
output/test_network_safety
clang++ -std=c++17 -Wall -Wextra -Werror -Isrc tests/test_ota_progress.cpp -o output/test_ota_progress
output/test_ota_progress
clang++ -std=c++17 -Wall -Wextra -Werror -Ilib/hoplink/src -Icontroller/src tests/test_core2_bridge_native.cpp -o output/test_core2_bridge_native
output/test_core2_bridge_native
"$PYTHON_BIN" -m unittest discover -s tests -v
"$PYTHON_BIN" -m py_compile scripts/*.py
bash -n scripts/*.sh
git diff --check -- . ':!*.serial' ':!*.wire'
./scripts/build.sh
