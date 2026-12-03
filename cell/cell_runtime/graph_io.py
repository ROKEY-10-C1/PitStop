"""그래프 노드 attribute 읽기/쓰기 도우미.

찾은 attribute는 경로별로 저장해 두고 다시 쓴다(매번 경로 문자열을 해석하지 않게).
generic ROS2 Publisher의 중첩 필드는 Isaac 5.1에서 `inputs:header:stamp:sec`처럼 `:`로 이어진다.
og.Controller.attribute()는 경로를 `.`으로 나누므로 필드 이름에 `.`을 쓰면 안 된다.
"""
import carb
import omni.graph.core as og


class GraphIO:
    def __init__(self, graph):
        self.graph = graph
        self.cache = {}
        self.warned = set()

    def attr(self, node, name):
        path = "%s/%s.%s" % (self.graph, node, name)
        handle = self.cache.get(path)
        if handle is None or not handle.is_valid():
            handle = self.cache[path] = og.Controller.attribute(path)
        return handle

    def get(self, node, name, default=None):
        try:
            return self.attr(node, name).get()
        except Exception:
            return default

    def set(self, node, name, value):
        try:
            self.attr(node, name).set(value)
            return True
        except Exception as error:
            key = node + "." + name
            if key not in self.warned:
                self.warned.add(key)
                carb.log_warn("[CellGraph] %s 입력 없음: %s" % (key, error))
            return False
