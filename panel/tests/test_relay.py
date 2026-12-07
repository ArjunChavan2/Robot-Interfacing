import os, socket, sys, threading, unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "tools"))
import relay


def echo_server() -> socket.socket:
    s = socket.create_server(("127.0.0.1", 0))
    def run():
        c, _ = s.accept()
        while data := c.recv(100):
            c.sendall(data.upper())
    threading.Thread(target=run, daemon=True).start()
    return s


class RelayTest(unittest.TestCase):
    def start(self, allow):
        target = echo_server()
        listen = socket.create_server(("127.0.0.1", 0))
        threading.Thread(target=relay.serve, args=(listen, allow, ("127.0.0.1", target.getsockname()[1])), daemon=True).start()
        return listen.getsockname()[1]

    def test_allowed_client_is_forwarded_both_ways(self):
        c = socket.create_connection(("127.0.0.1", self.start({"127.0.0.1"})), timeout=2)
        c.sendall(b'{"op":"x"}\n')
        self.assertEqual(c.recv(100), b'{"OP":"X"}\n')

    def test_other_address_is_refused(self):
        c = socket.create_connection(("127.0.0.1", self.start({"10.1.2.3"})), timeout=2)
        self.assertEqual(c.recv(100), b"")  # closed without reaching the runtime


if __name__ == "__main__":
    unittest.main()
