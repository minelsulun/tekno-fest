# tekno-fest
Developed as part of the TEKNOFEST Rocket Competition, this project is an embedded flight control system designed to monitor rocket flight using real-time sensor data and autonomously control payload deployment and parachute activation based on predefined flight conditions.

The system processes data from a BMP280 pressure sensor, BNO055 inertial measurement sensor, and GPS module to monitor altitude, position, velocity, acceleration, and orientation. It identifies critical flight phases, including launch, apogee, and descent, and triggers the corresponding mechanisms accordingly.

Flight data is also recorded on an SD card in CSV format for post-flight analysis. The project involved embedded systems programming, sensor integration, MicroPython development, GPS data processing, and UART, I2C, and SPI communication protocols.
