"""매 스텝 xformOp 쓰기를 모아 session 레이어에 한 번에 쓴다.

Usd API로 attribute를 하나씩 Set하면 쓸 때마다 변경 알림이 나간다. 여기서는 스텝 동안 값을 모았다가
flush()에서 Sdf.ChangeBlock 하나로 session 레이어 spec에 직접 쓴다(알림 1번).
attribute 타입(double3/float3 등)은 처음 한 번 장면에서 읽어 두고 그 타입으로 변환한다.
"""
from pxr import Gf, Sdf

_VEC3 = {"double3": Gf.Vec3d, "float3": Gf.Vec3f, "half3": Gf.Vec3h}


class SessionXforms:
    def __init__(self, stage):
        self.stage = stage
        self.layer = stage.GetSessionLayer()
        self.types = {}                        # (prim 경로, attribute 이름) → Sdf.ValueTypeName
        self.pending = {}

    def set(self, path, name, value):
        self.pending[(path, name)] = value

    def type_of(self, key):
        if key not in self.types:
            prim = self.stage.GetPrimAtPath(key[0])
            attr = prim.GetAttribute(key[1]) if prim else None
            self.types[key] = attr.GetTypeName() if attr else None
        return self.types[key]

    def flush(self):
        if not self.pending:
            return
        items = [(key, self.type_of(key), value) for key, value in self.pending.items()]
        self.pending = {}
        with Sdf.ChangeBlock():
            for (path, name), type_name, value in items:
                if type_name is None:
                    continue                   # 장면에 없는 prim·attribute는 건너뜀
                spec = Sdf.CreatePrimInLayer(self.layer, path)
                attr = spec.attributes.get(name) or Sdf.AttributeSpec(spec, name, type_name)
                cast = _VEC3.get(str(type_name))
                attr.default = cast(*value) if cast else float(value)
