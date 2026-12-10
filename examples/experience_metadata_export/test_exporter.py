import unittest
from exporter import export


class Provider:
    def get_all_streams(self):
        return ["a", "b"]

    def get_num_data(self, stream):
        return 2 if stream == "a" else 0

    def get_first_time_ns(self, stream, domain):
        return 10

    def get_last_time_ns(self, stream, domain):
        return 100


class ExportTests(unittest.TestCase):
    def test_allowlist(self):
        result = export(Provider(), ["a", "b", "c"], start_ns=20, end_ns=50,
                        time_domain="test", authorized=True)
        self.assertEqual([r["status"] for r in result["streams"]], ["overlap", "unavailable", "unavailable"])
        self.assertEqual(result["streams"][0]["first_ns"], 20)
        self.assertFalse(result["raw_media_included"])

    def test_consent(self):
        with self.assertRaises(PermissionError):
            export(Provider(), ["a"], start_ns=0, end_ns=10, time_domain="test")

    def test_interval(self):
        with self.assertRaises(ValueError):
            export(Provider(), ["a"], start_ns=20, end_ns=10, time_domain="test", authorized=True)


if __name__ == "__main__":
    unittest.main()
