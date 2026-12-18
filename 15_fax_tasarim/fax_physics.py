"""FAX tasarımı için fizik sabitleri: 13_autonomous_climb/physics.py'yi alır, yalnız geometriye
bağlı olanları yeni CAD'e göre değiştirir. Motor/redüktör/vakum varsayımları AYNI kalır."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "13_autonomous_climb"))
import physics as _base

globals().update({k: v for k, v in vars(_base).items() if not k.startswith("_")})

_ozet = Path(__file__).resolve().parents[1] / "src" / "vacuum_fax_description" / "ozet.json"
_data = json.loads(_ozet.read_text()) if _ozet.exists() else {}

MASS = _data.get("toplam_kutle_kg", 3.737)             # kg, CAD hacmi x varsayılan yoğunluk
AREA = _data.get("conta_kesit_alani_m2", 0.042512)     # m², conta iç alanı (eskisi 0.04)
RADIUS = _data.get("yuvarlanma_yaricapi_m", 0.039)     # m, tambur 35 mm + palet 4 mm
PITCH_RADIUS = _data.get("hatve_yaricapi_m", 0.037)    # m, palet orta çizgisi (varsayım)
V_MAX = OMEGA * PITCH_RADIUS                           # m/s, aynı motor/redüktör (41 dev/dk, 2:1)
TRACK_WIDTH = 0.045                                    # m, palet genişliği
