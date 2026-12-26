"""在仓库根目录运行。用虚拟串口回放真实固件的模拟帧。"""
import contextlib
import io
import os
from pathlib import Path
import pty
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from sample import PACKET, collect, decode, paired, summarize, unpack


class Analysis(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.path = Path("build/gas-sim/simulated.bin")
        cls.rows = unpack(cls.path)

    def test_fit(self):
        complete, pairs = paired(self.rows)
        self.assertEqual(len(complete), 4)
        # 当前实机参数下，合成负载的两个端点缺少匹配的双向匀速样本。
        self.assertEqual(len(pairs), 4 * 3 * 32)
        self.assertEqual({r["mm"] for r in pairs}, set(range(175, 331, 5)))
        for r in pairs:
            if r["mm"] in (175, 330):
                expected = "有效双向样本不足" if min(r["n_out"], r["n_in"]) < 5 else "伸收姿态或速度不匹配"
                self.assertEqual(r["reason"], expected)
                self.assertNotIn("Fc_N", r)
            else:
                self.assertEqual(r["reason"], "")
        summary, fits = summarize(pairs)
        self.assertEqual(len(summary), 4 * 30)
        self.assertTrue(all(r["rounds"] == 3 for r in summary))
        self.assertEqual({r["mm"] for r in summary}, set(range(180, 326, 5)))
        for result in (fits[1], fits[3]):
            self.assertEqual(result["trend"], "压缩时上升")
            self.assertAlmostEqual(result["a0"], 400 if result["group"] == 1 else 410, delta=.2)
            self.assertAlmostEqual(result["a1"], -40, delta=.2)
            self.assertLess(result["MAE_N"], .05)

    def test_partial_attempt(self):
        incomplete = [r for r in self.rows if r[1].stage not in (9, 11)]
        self.assertEqual(paired(incomplete), (set(), []))

    def test_corruption(self):
        buf = bytearray(b"partial" + self.path.read_bytes()[:PACKET.size*4])
        buf[7 + PACKET.size + 60] ^= 1
        self.assertEqual([x.seq for x in decode(buf)], [0, 2, 3])

    def test_serial_fault(self):
        line = "[GS-ERR] E03 1234 ms A组 左腿 收腿 | 关节反馈超时 | 失能锁定"
        text = (line + "\r\n").encode()
        frame = self.path.read_bytes()[:PACKET.size]
        for prefix in (b"", frame):
            with tempfile.TemporaryDirectory() as tmp, patch("serial.Serial") as port:
                # 模拟中文字符被拆包、重复上报和红灯后才连接。
                port.return_value.__enter__.return_value.read.side_effect = [
                    prefix + text[:22], text[22:], text, KeyboardInterrupt()
                ]
                path = Path(tmp) / "capture.bin"
                with contextlib.redirect_stdout(io.StringIO()) as out:
                    self.assertEqual(collect("mock", path), bool(prefix))
                self.assertEqual(out.getvalue().count(line), 2)
                self.assertEqual(path.read_bytes(), prefix + text * 2)
                self.assertEqual(len(list(decode(bytearray(path.read_bytes())))), int(bool(prefix)))

    def test_status_only(self):
        from sample import main
        with tempfile.TemporaryDirectory() as tmp, patch("serial.Serial") as port:
            folder = Path(tmp) / "log"
            fault = "[GS-ERR] E02 1234 ms A组 左腿 收腿 | 遥控超时\r\n".encode()
            chunks = [b"O", b"K\r\nOK\r", b"\n" + fault[:22], fault[22:] + fault]
            port.return_value.__enter__.return_value.read.side_effect = chunks + [KeyboardInterrupt()]
            with patch("sys.argv", ["sample.py", "--port", "mock", "--out", str(folder)]), \
                    contextlib.redirect_stdout(io.StringIO()) as out:
                main()
            status = [s for s in out.getvalue().splitlines() if s == "OK" or s.startswith("[GS-ERR]")]
            self.assertEqual(status, ["OK", "OK"] + [fault.decode().strip()] * 2)
            self.assertEqual((folder / "status.log").read_bytes(), b"".join(chunks))
            self.assertFalse((folder / "capture.bin").exists())

    def test_serial(self):
        master, slave = pty.openpty()
        def send():
            time.sleep(.2)
            with self.path.open("rb") as src:
                while chunk := src.read(4096):
                    while chunk:
                        chunk = chunk[os.write(master, chunk):]
        writer = threading.Thread(target=send, daemon=True)
        try:
            with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
                path = Path(tmp) / "capture.bin"
                writer.start()
                collect(os.ttyname(slave), path)
                self.assertEqual(len(paired(unpack(path))[0]), 4)
        finally:
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
