from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]


class TestOptionalOledDefault(unittest.TestCase):
    def test_oled_is_disabled_by_tracked_default_and_task_creation_is_gated(self):
        config = (ROOT / "Hiwonder/System/global_conf.h").read_text()
        freertos = (ROOT / "core/src/freertos.c").read_text()
        self.assertRegex(config, r"(?m)^#define\s+ENABLE_OLED\s+0\b")
        self.assertRegex(freertos, re.compile(
            r"#if ENABLE_OLED\s*/\* OLED support remains.*?"
            r"oled_taskHandle\s*=\s*osThreadNew\(oled_task_entry.*?"
            r"#endif", re.S))
        self.assertIn("i2c_bus_mutexHandle = osMutexNew(&i2c_bus_mutex_attributes)", freertos)


if __name__ == "__main__":
    unittest.main()
