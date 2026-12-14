![Unit tests](https://github.com/aperedo0/stm32-sensor-node/actions/workflows/unit-tests.yml/badge.svg)

# STM32 Sensor Node

An embedded environmental monitoring system built on the STM32 NUCLEO-F446RE (ARM Cortex-M4) using C, STM32 HAL, and FreeRTOS.

The firmware interfaces with a BME280 environmental sensor over I2C, provides an interactive UART command-line interface, and supports periodic sensor reporting, PWM LED brightness control, and ADC measurements using DMA.

The project includes hardware in the loop testing, hardware-independent C unit tests, continuous integration through GitHub Actions, and physical signal validation using a logic analyzer.

## Firmware Features

- FreeRTOS multitasking with dedicated shell and sensor reporting tasks.
- Interrupt driven event handling using a message queue.
- UART and I2C mutex synchronization with priority inheritance.
- BME280 temperature, humidity, and pressure measurements over I2C.
- Interactive UART shell operating at 115200 baud.
- Hardware timer based PWM for LED brightness control.
- ADC measurements using DMA.
- HardFault diagnostic reporting through Cortex M fault status registers.
- Hardware independent sensor calculation functions.
- Six Python hardware in the loop tests.
- Fifteen C unit test checks.
- Automated unit testing through GitHub Actions.

## System Architecture

```mermaid
flowchart TD
    A[UART RX Interrupt] --> C[Event Queue]
    B[GPIO Button Interrupt] --> C
    C --> D[Shell Task]

    D --> F[UART Mutex]
    E[Report Task] --> F
    D --> G[I2C Mutex]
    E --> G

    F --> H[USART2]
    G --> I[I2C1]
    I --> J[BME280 Sensor]

    D --> K[TIM2 PWM]
    K --> L[Green LED]

    M[ADC1] --> N[DMA Buffer]
    N --> D
```

The firmware uses FreeRTOS to separate command processing from periodic sensor reporting. Interrupt callbacks place incoming UART characters and button events into a message queue for processing by the shell task.

Mutexes with priority inheritance protect shared UART and I2C resources. Hardware timers control LED brightness using PWM, while DMA transfers ADC measurements into memory.

## Hardware

### Physical Setup

![STM32 sensor node hardware setup](docs/images/board_setup.jpg)

| Component | Description |
|---|---|
| NUCLEO-F446RE | STM32 ARM Cortex M4 microcontroller development board |
| BME280 | Temperature, humidity, and pressure sensor |
| Logic analyzer | 8 channel digital signal analyzer |
| Breadboard | Hardware prototyping and electrical connections |
| Jumper wires | Connections between hardware components |

### Pin Configuration

| Peripheral | STM32 Pin | Function |
|---|---|---|
| I2C1 | PB8 | SCL |
| I2C1 | PB9 | SDA |
| USART2 | PA2 | UART TX |
| USART2 | PA3 | UART RX |
| TIM2 CH1 | PA5 | LED PWM |
| GPIO | PC13 | User button |
| ADC1 | PA0 | Analog voltage measurement |

The BME280 communicates over I2C using address `0x77`. Serial communication operates at 115200 baud through the ST-LINK virtual COM port.

## Hardware Validation

Physical signals were captured using a logic analyzer and PulseView to verify firmware behavior.

### I2C Communication

BME280 chip identification response showing device address `0x77` and chip ID `0x60`.

![I2C capture](docs/images/i2c_capture.png)

### PWM Signal

Hardware timer generated PWM signal demonstrating approximately 50% duty cycle for LED brightness control.

![PWM capture](docs/images/pwm_capture.png)

## Automated Testing

### Hardware Tests

Six automated Python tests communicate with the physical STM32 over UART using pytest and PySerial.

The tests verify:

* Unknown command rejection
* LED control and status updates
* BME280 sensor identification
* Environmental sensor readings
* Celsius and Fahrenheit conversion consistency
* Supply voltage measurements

Run the hardware tests with the STM32 connected:

```bash
pytest tests/hardware -v
```

![Hardware test results](docs/images/pytest_pass.png)

### Unit Tests

Fifteen C unit checks validate sensor calculations independently of the physical hardware.

```bash
sh tests/unit/run_unit_tests.sh
```

### Continuous Integration

GitHub Actions automatically executes the C unit tests on pushes and pull requests.

The CI workflow was validated by deliberately introducing a temperature conversion error, observing the test failures, and restoring the correct implementation.

## Build and Run

### Requirements

* STM32CubeIDE
* STM32 NUCLEO-F446RE
* BME280 environmental sensor
* Python, pytest, and PySerial for hardware testing

### Setup

1. Clone the repository.

   ```bash
   git clone https://github.com/aperedo0/stm32-sensor-node.git
   ```

2. Import the project into STM32CubeIDE.
3. Connect the BME280 using the pin configuration documented above.
4. Connect the Nucleo to the computer through USB.
5. Build and flash the firmware.
6. Open a serial terminal at 115200 baud.

### Available Commands

| Command | Description |
|---|---|
| `led_on` | Turn on the LED |
| `led_off` | Turn off the LED |
| `status` | Display LED brightness and button press count |
| `sensor_id` | Read the BME280 chip ID |
| `temp` | Read temperature |
| `humidity` | Read humidity |
| `pressure` | Read atmospheric pressure |
| `read` | Read environmental measurements |
| `auto_on` | Enable periodic sensor reporting |
| `auto_off` | Disable periodic sensor reporting |
| `a0_voltage` | Read analog input voltage |
| `supply_voltage` | Read supply voltage |
| `chip_temp` | Read internal microcontroller temperature |
| `crash_bad_address` | Intentionally trigger a memory access fault |
| `crash_divide_by_zero` | Intentionally trigger a division by zero fault |

The crash commands are intended for fault diagnostic testing.

## Lessons Learned

Throughout this project, I developed practical experience in:

* Configuring STM32 peripherals and understanding alternate pin functions.
* Communicating with external sensors through I2C.
* Implementing interrupt driven firmware.
* Managing concurrent tasks using FreeRTOS.
* Protecting shared resources using mutexes.
* Using message queues to transfer events from interrupts to tasks.
* Configuring hardware timers for PWM generation.
* Using DMA to transfer ADC measurements into memory.
* Debugging firmware faults using Cortex M diagnostic registers.
* Validating digital signals with a logic analyzer.
* Separating hardware dependencies from application logic to enable unit testing.
* Automating firmware validation using pytest and GitHub Actions.
