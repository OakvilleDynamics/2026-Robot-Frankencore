# Oakville Dynamics "FrankenCore" Testing

2026 FRC Source Code for Rebuilt, using WPILib 2027 with "FrankenCore".

> [!NOTE]
> This repository is intended for use with a "FrankenCore" robot, which is running SystemCore software on a Raspberry Pi 5 and associated CAN bus hardware. If you are using a different robot configuration, this repository may not be suitable for your needs.

## Build Status

| Action   | Status                                                                                                                                                                                                                    |
| -------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| CI       | [![Build](https://github.com/OakvilleDynamics/2026-Robot-Frankencore/actions/workflows/ci.yml/badge.svg)](https://github.com/OakvilleDynamics/2026-Robot-Frankencore/actions/workflows/ci.yml)                            |
| Qodana   | [![Qodana](https://github.com/OakvilleDynamics/2026-Robot-Frankencore/actions/workflows/qodana.yml/badge.svg)](https://github.com/OakvilleDynamics/2026-Robot-Frankencore/actions/workflows/qodana.yml)                   |
| CodeQL   | [![CodeQL Scanning](https://github.com/OakvilleDynamics/2026-Robot-Frankencore/actions/workflows/codeql.yml/badge.svg)](https://github.com/OakvilleDynamics/2026-Robot-Frankencore/actions/workflows/codeql.yml)          |
| Spotless | [![Syntax Check](https://github.com/OakvilleDynamics/2026-Robot-Frankencore/actions/workflows/syntax-check.yml/badge.svg)](https://github.com/OakvilleDynamics/2026-Robot-Frankencore/actions/workflows/syntax-check.yml) |

## Key differences from the 2026 FRC Source Code

1. Updated to WPILib `2027.0.0-alpha-8`, including updated libraries and dependencies
2. Non-updated libraries were removed or placeholders if such libraries are not available for WPILib `2027.0.0-alpha-8`

> [!WARNING]
> This should never be used as competition code, and is only intended for research purposes. The FrankenCore robot is not a standard FRC robot, and may not be suitable for competition use.

## Setting up a "FrankenCore" robot

1. Follow the instructions in the [SystemCore@Home](https://www.chiefdelphi.com/uploads/short-url/bMjNClCJei8I3D3XVXvLDT4Kko8.pdf) post (Other related documentation my be found on ChiefDelphi)
2. Connect via Wi-Fi or Ethernet to the Raspberry Pi 5 running SystemCore software
3. Configure connection settings
4. Connect to robot (Ensure CAN bus is connected and configured properly)
5. Deploy code to robot and test

More documentation on the specific findings of this project can be found in the [`docs`](docs/) folder.

## Requirements

- WPILib `2027.0.0-alpha-8` or higher (for building and deploying robot code)
- Raspberry Pi 5 4GB or higher (for running SystemCore software)
- CAN bus hardware (for communication between the Raspberry Pi and robot components)
  - A [Waveshare SN65HVD230](https://a.co/d/0aSDTU1l) is used for testing, but other CAN bus hardware may be used as well
- Internet connection (for Gradle to download dependencies)
