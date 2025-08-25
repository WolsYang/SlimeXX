# Zephyr LSM6DSR Attitude Estimation with Kalman Filter

This project is a Zephyr RTOS application that uses an LSM6DSR 6-axis IMU to perform attitude estimation (pitch and roll) with a Kalman filter.

The application reads accelerometer and gyroscope data, fuses it using a Kalman filter to cancel out noise and drift, and prints the resulting pitch and roll angles to the console log.

## Project Components

-   `src/main.c`: The main application file. It initializes the sensor and Kalman filters, and contains the main loop for reading and processing data.
-   `drivers/lsm6dsr_driver.c/h`: A custom driver for the LSM6DSR sensor, built using the Zephyr I2C API.
-   `kalman_filter.c/h`: A simple C implementation of a Kalman filter for 2D state estimation.
-   `prj.conf`: The project configuration file. It enables I2C, logging, and floating-point support.
-   `CMakeLists.txt`: The build script for the project.

## Prerequisites

-   A working Zephyr development environment. See the [Zephyr Getting Started Guide](https://docs.zephyrproject.org/latest/getting_started/index.html).
-   A board with an LSM6DSR sensor connected via I2C.

## Configuration

Before building, you must provide a device tree overlay file for your specific board to define the LSM6DSR sensor on the I2C bus.

1.  Create a file named `boards/<your_board_name>.overlay` in the project root. For example, if you are using a `nrf52840dk_nrf52840`, the file would be `boards/nrf52840dk_nrf52840.overlay`.

2.  Add the following content to the overlay file, adjusting the I2C controller (`&i2c0`) and sensor address (`@6a`) as needed for your hardware setup.

    ```devicetree
    &i2c0 { // Or &i2c1, etc.
        lsm6dsr: lsm6dsr@6a { // Or @6b if SA0 is high
            compatible = "st,lsm6dsr";
            reg = <0x6a>;
            label = "LSM6DSR";
        };
    };
    ```

## How to Build and Run

1.  Open a terminal in the project directory.
2.  Build the application using `west`:

    ```bash
    west build -b <your_board_name>
    ```
    For example:
    ```bash
    west build -b nrf52840dk_nrf52840
    ```

3.  Flash the application to your board:
    ```bash
    west flash
    ```

## Expected Output

Once the application is running, you can view the log output through a serial terminal (like `minicom`, `putty`, or `west monitor`). The output will look like this:

```
*** Booting Zephyr OS build v3.x.x ***
[00:00:00.005,000] <inf> main: LSM6DSR Kalman Attitude Estimation
[00:00:00.010,000] <inf> lsm6dsr_driver: LSM6DSR WHO_AM_I check OK.
[00:00:00.115,000] <inf> lsm6dsr_driver: LSM6DSR initialized successfully.
[00:00:00.120,000] <inf> main: Kalman filters initialized.
[00:00:00.225,000] <inf> main: Pitch: 0.52 deg, Roll: -1.15 deg
[00:00:00.235,000] <inf> main: Pitch: 0.53 deg, Roll: -1.14 deg
[00:00:00.245,000] <inf> main: Pitch: 0.55 deg, Roll: -1.13 deg
...
```
