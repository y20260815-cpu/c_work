import bisect
from pathlib import Path
import re
import unittest


ROOT = Path(__file__).resolve().parents[1]


class HangulFontTests(unittest.TestCase):
    def test_control_and_sensor_menu_labels_have_visible_glyphs(self):
        source = (ROOT / "main" / "ui" / "sweeper_ui.cpp").read_text(
            encoding="utf-8"
        )
        table = (
            ROOT / "components" / "ycb_lcd" / "src" / "font" / "malgun_kssm_32.h"
        ).read_text(encoding="ascii")
        entries = re.findall(
            r"/\* U\+[0-9A-F]+ \*/\s*\{\s*(\d+),\s*\{(.*?)\}\s*\}",
            table,
            re.S,
        )
        indices = [int(index) for index, _ in entries]
        self.assertEqual(indices, sorted(set(indices)))
        label_tables = re.findall(
            r"s_(?:control|sensor)_setting_names\[[^\]]+\]\s*=\s*\{(.*?)\};",
            source,
            re.S,
        )
        self.assertEqual(len(label_tables), 2)
        characters = {
            character
            for table in label_tables
            for label in re.findall(r'"([^"]*)"', table)
            for character in label
            if "\uac00" <= character <= "\ud7a3"
        }
        self.assertTrue(characters)
        for character in sorted(characters):
            with self.subTest(codepoint=f"U+{ord(character):04X}"):
                index = ord(character) - 0xAC00
                position = bisect.bisect_left(indices, index)
                self.assertLess(position, len(indices), "Missing Hangul glyph")
                self.assertEqual(indices[position], index, "Missing Hangul glyph")
                bitmap = [
                    int(value, 16)
                    for value in re.findall(r"0x([0-9A-F]{2})", entries[position][1])
                ]
                self.assertEqual(len(bitmap), 512)
                self.assertTrue(any(bitmap), "Blank Hangul glyph")


if __name__ == "__main__":
    unittest.main()
