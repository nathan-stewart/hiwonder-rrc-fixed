from pathlib import Path
import unittest


ROOT = Path(__file__).resolve().parents[1]


class IndicatorGPIOConfigTests(unittest.TestCase):
    def test_discrete_led_ownership_and_off_initialization(self):
        main_h = (ROOT / "core/inc/main.h").read_text()
        gpio = (ROOT / "core/src/gpio.c").read_text()
        ioc = (ROOT / "RosRobotControllerM4.ioc").read_text()
        self.assertIn("#define SHUTDOWN_LED2_Pin GPIO_PIN_10", main_h)
        self.assertIn("#define SHUTDOWN_LED3_Pin GPIO_PIN_11", main_h)
        self.assertNotIn("LED_SYS_Pin", main_h)
        self.assertNotIn("LCD_BLK_Pin", main_h)
        off_write = "HAL_GPIO_WritePin(GPIOD, SHUTDOWN_LED2_Pin|SHUTDOWN_LED3_Pin, GPIO_PIN_SET)"
        self.assertIn(off_write, gpio)
        self.assertLess(gpio.index(off_write), gpio.index("HAL_GPIO_Init(GPIOD, &GPIO_InitStruct)"))
        self.assertIn("GPIO_InitStruct.Pin = SHUTDOWN_LED2_Pin|SHUTDOWN_LED3_Pin", gpio)
        self.assertNotIn("MASTER_RX_Pin", gpio)
        indexed_pins = [line.split("=", 1)[0] for line in ioc.splitlines()
                        if line.startswith("Mcu.Pin") and "=" in line]
        pin_indices = [key.removeprefix("Mcu.Pin") for key in indexed_pins
                       if key.removeprefix("Mcu.Pin").isdigit()]
        self.assertEqual(len(pin_indices), len(set(pin_indices)))
        self.assertIn("PD10.GPIO_Label=SHUTDOWN_LED2", ioc)
        self.assertIn("PD11.GPIO_Label=SHUTDOWN_LED3", ioc)

    def test_pd9_uart_rx_and_unused_backlight_no_longer_own_pins(self):
        main_h = (ROOT / "core/inc/main.h").read_text()
        usart = (ROOT / "core/src/usart.c").read_text()
        lcd = (ROOT / "Hiwonder/Portings/lcd_porting.c").read_text()
        self.assertIn("#define MASTER_RX_Pin GPIO_PIN_9", main_h)
        self.assertIn("GPIO_InitStruct.Pin = MASTER_TX_Pin|MASTER_RX_Pin", usart)
        self.assertIn("GPIO_InitStruct.Alternate = GPIO_AF7_USART3", usart)
        self.assertNotIn("LCD_BLK_Pin", lcd)
        self.assertIn("PD11 is LED3", lcd)

    def test_pwm_and_heartbeat_are_serviced_by_existing_tasks(self):
        main = (ROOT / "core/src/main.c").read_text()
        app = (ROOT / "Hiwonder/System/app.c").read_text()
        self.assertIn("if (htim->Instance == TIM14)", main)
        self.assertIn("discrete_leds_pwm_tick();", main)
        self.assertIn("rgb_led_status_service(HAL_GetTick());", app)
        self.assertIn("osDelay(10u);", app)


if __name__ == "__main__":
    unittest.main()
