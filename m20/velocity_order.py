"""In-order browser velocity updates, called under the destination's velocity lock."""
from collections import OrderedDict
import re


class VelocityOrder:
    """A release fences all previously issued velocity packets from that client.

    Streams are deliberately separate for normal driving and SDK teleoperation.
    Legacy clients sending no ordering metadata keep their existing watchdog.
    """
    def __init__(self):
        self._clients = OrderedDict()

    def accept(self, req, *, stream='manual', instance=None, generation=None):
        fields = ('velocity_client_id', 'velocity_seq', 'server_instance', 'connection_generation')
        if not any(name in req for name in fields):
            return
        client, number, server, epoch = (req.get(name) for name in fields)
        if (not isinstance(client, str) or not re.fullmatch(r'[A-Za-z0-9_-]{16,96}', client)
                or not isinstance(server, str) or not re.fullmatch(r'[a-f0-9]{32}', server)
                or any(type(v) is not int or not 0 <= v <= 2**53-1 for v in (epoch, number))):
            raise ValueError('遥控请求缺少有效的连接与顺序信息')
        if ((instance is not None and instance != server)
                or (generation is not None and epoch != generation)):
            raise ValueError('遥控请求属于旧连接，请松开按键后重试')
        key = (stream, server, client)
        if (epoch, number) <= self._clients.get(key, (-1, -1)):
            raise ValueError('已丢弃过期的遥控请求')
        self._clients[key] = (epoch, number)
        self._clients.move_to_end(key)
        if len(self._clients) > 1024:
            self._clients.popitem(last=False)
