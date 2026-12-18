# -*- coding: utf-8 -*-
# FreeCAD makrosu: FAX robot montaji (mm, Z yukari, +X on/kamera, Y kisa kenar)
import os, math, itertools
import FreeCAD as App
import Part

# ------------------------------------------------------------------ AYARLAR
PART_DIR = r"/home/erdem/FAX-Robot-PCB/mech"          # kendi parcalarin
FAN_STEP = r"/home/erdem/FAX-Robot-PCB/mech/fan_unitesi.step"      # hazir fan unitesi
CAM_STEP = r"/home/erdem/FAX-Robot-PCB/mech/kamera_modulu.step"    # hazir kamera modulu
OUT_DIR = r"/home/erdem/FAX-Robot-PCB/mech"           # montaj STEP klasoru
OUT_NAME = "Montaj.step"

PABUC = False            # True: 80 palet pabucu eklenir
BRAKET_Z_MODU = "taban"  # "taban": braket tabani Z=55'e oturur | "eksen": braket ekseni Z=77
MIL_TAHRIK_HIZA = "ic"   # "ic": ic uc Y=+-109 | "dis": dis uc Y=+-187
FAN_ROT_DEG = 0          # None: otomatik; sayi verilirse 0/90/180/270
FAN_EMIS_LOCAL = (126.95, -205.57)   # None: otomatik; fan yerel emis merkezi
FAN_Z_REF_LOCAL = 3.0    # None: bbox ZMin; fan yerel Z (emis contasi alt yuzu) -> montajda Z=51
CAM_ROT_DEG = 180        # None: otomatik (lens +X); sayi verilirse Z donusu
CAM_ANCHOR_LOCAL = (-30.0, -146.0)   # None: otomatik; 4 M2 deliginin yerel merkezi
CAM_Z_REF_LOCAL = 106.0  # None: bbox ZMin; ayak alt yuzu -> montajda Z=120

# Kullanici adi -> olasi dosya adlari
ALIAS = {
    "Alt_sasi": ["Alt_sasi"],
    "Oda": ["Oda"],
    "Oda_conta": ["Oda_conta", "Conta"],
    "Tambur_tahrik": ["Tambur_tahrik", "Tambur_on"],      # oluklu tambur
    "Tambur_serbest": ["Tambur_serbest", "Tambur_arka"],  # oluksuz tambur
    "Palet_bandi": ["Palet_bandi"],
    "Palet_pabucu": ["Palet_pabucu"],
    "Mil_tahrik": ["Mil_tahrik"],
    "Mil_arka": ["Mil_arka"],
    "Motor_36GP": ["Motor_36GP"],
    "Kasnak_36T": ["Kasnak_36T"],
    "Kasnak_18T": ["Kasnak_18T"],
    "Motor_braketi": ["Motor_braketi"],
    "Kayis_GT2": ["Kayis_GT2"],
    "Ust_kapak": ["Ust_kapak"],
    "Kamera_kulesi": ["Kamera_kulesi"],
}

COLORS = {
    "Alt_sasi": (0.70, 0.72, 0.76), "Oda": (0.25, 0.55, 0.85), "Oda_conta": (0.10, 0.10, 0.10),
    "Fan": (0.95, 0.60, 0.15), "Tambur_tahrik": (0.80, 0.30, 0.30), "Tambur_serbest": (0.90, 0.55, 0.55),
    "Palet_bandi": (0.15, 0.15, 0.15), "Palet_pabucu": (0.35, 0.35, 0.35),
    "Mil_tahrik": (0.85, 0.85, 0.20), "Mil_arka": (0.65, 0.85, 0.30),
    "Motor_36GP": (0.20, 0.65, 0.35), "Kasnak_36T": (0.60, 0.35, 0.80), "Kasnak_18T": (0.80, 0.50, 0.90),
    "Motor_braketi": (0.95, 0.80, 0.30), "Kayis_GT2": (0.05, 0.05, 0.05),
    "Ust_kapak": (0.60, 0.80, 0.95), "Kamera_kulesi": (0.95, 0.95, 0.95), "Kamera": (0.15, 0.60, 0.60),
}

# ------------------------------------------------------------------ YARDIMCILAR
V = App.Vector
doc = App.newDocument("FAX_Montaj")
containers = []   # (ad, App::Part)
worlds = []       # (ad, dunya sekli)
flat_colors = {}
warns = []


def warn(msg):
    warns.append(msg)
    App.Console.PrintWarning("UYARI: %s\n" % msg)


def rx(a): return App.Rotation(V(1, 0, 0), a)
def ry(a): return App.Rotation(V(0, 1, 0), a)
def rz(a): return App.Rotation(V(0, 0, 1), a)
def PL(x=0, y=0, z=0, rot=None): return App.Placement(V(x, y, z), rot if rot else App.Rotation())


def frame(ex, ey, ez, o):
    m = App.Matrix(ex.x, ey.x, ez.x, o.x, ex.y, ey.y, ez.y, o.y, ex.z, ey.z, ez.z, o.z, 0, 0, 0, 1)
    return App.Placement(m)


def find_file(key):
    names = ALIAS.get(key, [key])
    files = {}
    for f in os.listdir(PART_DIR):
        b, e = os.path.splitext(f)
        if e.lower() in (".step", ".stp"):
            files[b.lower()] = os.path.join(PART_DIR, f)
    for n in names:
        if n.lower() in files:
            return files[n.lower()]
    return None


_cache = {}
def load_shape(key=None, path=None):
    p = path or find_file(key)
    if not p or not os.path.exists(p):
        return None
    if p not in _cache:
        s = Part.read(p)
        _cache[p] = s
    return _cache[p]


def set_color(obj, color):
    if App.GuiUp and color:
        try:
            obj.ViewObject.ShapeColor = color
        except Exception:
            pass


def add_part(name, shape, pl, color_key=None):
    if shape is None:
        warn("%s: sekil yok, atlandi" % name)
        return None
    cont = doc.addObject("App::Part", name)
    cont.Label = name
    feat = doc.addObject("Part::Feature", name + "_sekil")
    feat.Shape = shape
    cont.addObject(feat)
    cont.Placement = pl
    set_color(feat, COLORS.get(color_key or name.split("__")[0], (0.7, 0.7, 0.7)))
    w = shape.copy()
    w.transformShape(pl.toMatrix())
    containers.append((name, cont))
    worlds.append((name, w))
    flat_colors[name] = COLORS.get(color_key or name.split("__")[0], (0.7, 0.7, 0.7))
    return cont


def cyl_faces(shape):
    out = []
    for f in shape.Faces:
        try:
            s = f.Surface
            if isinstance(s, Part.Cylinder):
                out.append((f, s))
        except Exception:
            pass
    return out


def hole_centers(shape, rmin, rmax, axis=V(0, 0, 1), tol=1e-3):
    pts = []
    for f, s in cyl_faces(shape):
        if rmin <= s.Radius <= rmax and abs(abs(s.Axis.normalize().dot(axis)) - 1) < tol:
            c = s.Center
            key = (round(c.x, 2), round(c.y, 2))
            if key not in [(round(p.x, 2), round(p.y, 2)) for p in pts]:
                pts.append(V(c.x, c.y, 0))
    return pts


# ------------------------------------------------------------------ 1) SASI
sasi = load_shape("Alt_sasi")
add_part("Alt_sasi", sasi, PL(), "Alt_sasi")

# ------------------------------------------------------------------ 2) ODA + CONTA
oda = load_shape("Oda")
conta = load_shape("Oda_conta")
ODA = {"A": PL(-115, 0, -4), "B": PL(115, 0, -4, rz(180))}
for k, pl in ODA.items():
    add_part("Oda_" + k, oda, pl, "Oda")
    if conta is not None:
        add_part("Oda_conta_" + k, conta, pl, "Oda_conta")
    else:
        warn("Oda_conta dosyasi bulunamadi, atlandi")

# ------------------------------------------------------------------ 3) FAN
fan = load_shape(path=FAN_STEP)
fan_pl = {}
if fan is None:
    warn("Fan STEP bulunamadi: %s" % FAN_STEP)
else:
    fb = fan.BoundBox
    inlet = None
    big = [(s.Radius, s.Center) for f, s in cyl_faces(fan) if abs(abs(s.Axis.normalize().z) - 1) < 1e-3 and s.Radius >= 8]
    if big:
        inlet = max(big, key=lambda t: t[0])[1]
    best = None
    for kdeg in ([FAN_ROT_DEG] if FAN_ROT_DEG is not None else [0, 90, 180, 270]):
        r = rz(kdeg)
        cs = [r.multVec(V(x, y, 0)) for x in (fb.XMin, fb.XMax) for y in (fb.YMin, fb.YMax)]
        xmin, xmax = min(c.x for c in cs), max(c.x for c in cs)
        ymin, ymax = min(c.y for c in cs), max(c.y for c in cs)
        c = V(xmin + 41, ymin + 44, 0)
        if FAN_EMIS_LOCAL is not None:
            c = r.multVec(V(FAN_EMIS_LOCAL[0], FAN_EMIS_LOCAL[1], 0))
        sc = abs((xmax - xmin) - 121) + abs((ymax - ymin) - 124)
        if inlet is not None:
            ci = r.multVec(V(inlet.x, inlet.y, 0))
            sc += (ci - c).Length
        if best is None or sc < best[0]:
            best = (sc, kdeg, c, ci if inlet is not None else None)
    sc, kdeg, c_rot, ci = best
    if sc > 4 and not (FAN_ROT_DEG is not None and FAN_EMIS_LOCAL is not None):
        warn("Fan yerlesimi belirsiz (skor %.1f). FAN_ROT_DEG ve FAN_EMIS_LOCAL ile elle ver." % sc)
    if ci is not None:
        c_rot = V(ci.x, ci.y, 0) if FAN_EMIS_LOCAL is None and (ci - c_rot).Length < 3 else c_rot
    rel = App.Placement(V(-c_rot.x, -c_rot.y, 51 - (FAN_Z_REF_LOCAL if FAN_Z_REF_LOCAL is not None else fb.ZMin)), rz(kdeg))
    fan_pl["A"] = PL(-115, 0, 0) * rel
    fan_pl["B"] = PL(115, 0, 0, rz(180)) * rel
    print("Fan: rot=%s deg, emis yerel=(%.2f, %.2f)" % (kdeg, c_rot.x, c_rot.y))
    for k in ("A", "B"):
        add_part("Fan_" + k, fan, fan_pl[k], "Fan")
    # vida kontrolu: oda Ø3.4 delikleri
    holes = hole_centers(fan, 1.2, 2.1)
    exp = {"A": [(-115 + 31.5, -35.0), (-115 - 31.5, 35.0)], "B": [(115 - 31.5, 35.0), (115 + 31.5, -35.0)]}
    for k in ("A", "B"):
        wh = [fan_pl[k].multVec(h) for h in holes]
        for ex_, ey_ in exp[k]:
            d = min([math.hypot(h.x - ex_, h.y - ey_) for h in wh] or [999])
            if d > 0.5:
                warn("Fan %s vida deligi (%.1f, %.1f) ile eslesmiyor (en yakin %.2f mm)" % (k, ex_, ey_, d))
            else:
                print("Fan %s vida (%.1f, %.1f): tamam (%.2f mm)" % (k, ex_, ey_, d))

# ------------------------------------------------------------------ 4) TAMBURLAR
t_tah = load_shape("Tambur_tahrik")
t_ser = load_shape("Tambur_serbest")
for side, y0, tag in ((1, 142, "SAG"), (-1, -187, "SOL")):
    add_part("Tambur_tahrik_" + tag, t_tah, PL(-220, y0, 30, rx(-90)), "Tambur_tahrik")
    add_part("Tambur_serbest_" + tag, t_ser, PL(220, y0, 30, rx(-90)), "Tambur_serbest")

# ------------------------------------------------------------------ 5) MILLER
mil_t = load_shape("Mil_tahrik")
mil_a = load_shape("Mil_arka")
if mil_a is None:
    mil_a = Part.makeCylinder(4, 56)
    warn("Mil_arka dosyasi yok: Ø8 x 56 duz mil uretildi")
Lt = mil_t.BoundBox.ZMax if mil_t is not None else 75.0
La = mil_a.BoundBox.ZMax
for side, tag in ((1, "SAG"), (-1, "SOL")):
    # yerel Z=0 dis uc; +Z ice dogru
    rot = rx(90) if side == 1 else rx(-90)
    if MIL_TAHRIK_HIZA == "ic":
        y_dis = side * (109 + Lt)
    else:
        y_dis = side * 187
    add_part("Mil_tahrik_" + tag, mil_t, PL(-220, y_dis, 30, rot), "Mil_tahrik")
    print("Mil_tahrik %s: dis uc Y=%.1f, ic uc Y=%.1f (istenen 187 / 109)" % (tag, y_dis, y_dis - side * Lt))
    if abs(abs(y_dis) - 187) > 0.5 or abs(abs(y_dis - side * Lt) - 109) > 0.5:
        warn("Mil_tahrik boyu %.1f: dis 187 ve ic 109 ayni anda saglanamiyor (arada %d mm)" % (Lt, 187 - 109))
    add_part("Mil_arka_" + tag, mil_a, PL(220, side * 187, 30, rot), "Mil_arka")
    ic = side * 187 - side * La
    print("Mil_arka %s: dis uc Y=%.1f, ic uc Y=%.1f (istenen 131)" % (tag, side * 187, ic))
    if abs(abs(ic) - 131) > 0.5:
        warn("Mil_arka ic uc Y=%.1f, istenen 131" % ic)

# ------------------------------------------------------------------ 6) PALET BANDI
band = load_shape("Palet_bandi")
add_part("Palet_bandi_SAG", band, PL(0, 142, 30, rx(-90)), "Palet_bandi")
add_part("Palet_bandi_SOL", band, PL(0, -187, 30, rx(-90)), "Palet_bandi")

# ------------------------------------------------------------------ 7) PABUCLAR
if PABUC:
    pad = load_shape("Palet_pabucu")
    R, S, a, zc = 35.0, 440.0, 220.0, 30.0
    Lp = 2 * S + 2 * math.pi * R
    s2 = a
    s3 = s2 + math.pi * R
    s4 = s3 + S
    s5 = s4 + math.pi * R
    for yc, tag in ((164.5, "SAG"), (-164.5, "SOL")):
        for i in range(40):
            s = (i * 27.5) % Lp
            if s < s2:
                x, z, nx, nz = s, zc + R, 0.0, 1.0
            elif s < s3:
                f = (s - s2) / R
                x, z, nx, nz = a + R * math.sin(f), zc + R * math.cos(f), math.sin(f), math.cos(f)
            elif s < s4:
                x, z, nx, nz = a - (s - s3), zc - R, 0.0, -1.0
            elif s < s5:
                f = (s - s4) / R
                x, z, nx, nz = -a - R * math.sin(f), zc - R * math.cos(f), -math.sin(f), -math.cos(f)
            else:
                x, z, nx, nz = -a + (s - s5), zc + R, 0.0, 1.0
            o = V(x + nx * 7.0, yc, z + nz * 7.0)
            ez = V(-nx, 0, -nz)
            ey = V(0, 1, 0)
            ex = ey.cross(ez)
            add_part("Palet_pabucu_%s_%02d" % (tag, i + 1), pad, frame(ex, ey, ez, o), "Palet_pabucu")

# ------------------------------------------------------------------ 8) MOTOR + BRAKET
motor = load_shape("Motor_36GP")
brk = load_shape("Motor_braketi")
z_brk = 79.0 if BRAKET_Z_MODU == "taban" else 77.0
if BRAKET_Z_MODU == "taban":
    warn("Braket tabani Z=55'e oturuyor: braket ekseni Z=79, motor ekseni Z=77 (2 mm fark). BRAKET_Z_MODU='eksen' ile esitlenir.")
add_part("Motor_36GP_SAG", motor, PL(-236, 98, 77, rx(-90)), "Motor_36GP")
add_part("Motor_36GP_SOL", motor, PL(-236, -98, 77, rx(90)), "Motor_36GP")
add_part("Motor_braketi_SAG", brk, PL(-236, 98, z_brk, rz(180).multiply(rx(90))), "Motor_braketi")
add_part("Motor_braketi_SOL", brk, PL(-236, -98, z_brk, rx(90)), "Motor_braketi")

# ------------------------------------------------------------------ 9) KASNAK + KAYIS
k36 = load_shape("Kasnak_36T")
k18 = load_shape("Kasnak_18T")
gt2 = load_shape("Kayis_GT2")
d = V(-236 - (-220), 0, 77 - 30)
dn = V(d.x, 0, d.z)
dn.normalize()
ez_b = V(0, 1, 0)
ex_b = dn
ey_b = ez_b.cross(ex_b)
for side, tag in ((1, "SAG"), (-1, "SOL")):
    rot = rx(-90) if side == 1 else rx(90)
    add_part("Kasnak_36T_" + tag, k36, PL(-220, side * 105, 30, rot), "Kasnak_36T")
    add_part("Kasnak_18T_" + tag, k18, PL(-236, side * 105, 77, rot), "Kasnak_18T")
    y0 = 114 if side == 1 else -120
    add_part("Kayis_GT2_" + tag, gt2, frame(ex_b, ey_b, ez_b, V(-220, y0, 30)), "Kayis_GT2")

# ------------------------------------------------------------------ 10) KAMERA KULESI + MODUL
tower = load_shape("Kamera_kulesi")
add_part("Kamera_kulesi", tower, PL(236, 0, 55), "Kamera_kulesi")
cam = load_shape(path=CAM_STEP)
if cam is None:
    warn("Kamera STEP bulunamadi: %s" % CAM_STEP)
else:
    cb = cam.BoundBox
    hs = hole_centers(cam, 0.85, 1.35)
    sq = None
    for p in hs:
        if all(any(abs(q.x - (p.x + dx)) < 0.2 and abs(q.y - (p.y + dy)) < 0.2 for q in hs) for dx, dy in ((8, 0), (0, 8), (8, 8))):
            sq = V(p.x + 4, p.y + 4, 0)
            break
    if CAM_ANCHOR_LOCAL is not None:
        sq = V(CAM_ANCHOR_LOCAL[0], CAM_ANCHOR_LOCAL[1], 0)
    if sq is None:
        warn("Kamera: 8x8 mm M2 delik deseni bulunamadi, bbox merkezi kullanildi")
        sq = V((cb.XMin + cb.XMax) / 2, (cb.YMin + cb.YMax) / 2, 0)
    if CAM_ROT_DEG is not None:
        th = CAM_ROT_DEG
    else:
        th = 0.0
        lens = [(s.Radius, f.CenterOfMass, s.Axis.normalize()) for f, s in cyl_faces(cam) if abs(s.Axis.z) < 0.05 and s.Radius > 2.0]
        if lens:
            r_, cm, ax = max(lens, key=lambda t: t[0])
            ctr = V((cb.XMin + cb.XMax) / 2, (cb.YMin + cb.YMax) / 2, 0)
            dv = V(cm.x - ctr.x, cm.y - ctr.y, 0)
            ax2 = V(ax.x, ax.y, 0)
            ax2.normalize()
            if dv.dot(ax2) < 0:
                ax2 = ax2 * -1
            th = -math.degrees(math.atan2(ax2.y, ax2.x))
        else:
            warn("Kamera: lens ekseni bulunamadi, CAM_ROT_DEG=0")
    r = rz(th)
    rc = r.multVec(sq)
    cam_pl = App.Placement(V(236 - rc.x, 0 - rc.y, 120 - (CAM_Z_REF_LOCAL if CAM_Z_REF_LOCAL is not None else cb.ZMin)), r)
    add_part("Kamera_modulu", cam, cam_pl, "Kamera")
    print("Kamera: Z donusu %.1f deg" % th)

# ------------------------------------------------------------------ 11) UST KAPAK
add_part("Ust_kapak", load_shape("Ust_kapak"), PL(), "Ust_kapak")

doc.recompute()

# ------------------------------------------------------------------ KAYDET
os.makedirs(OUT_DIR, exist_ok=True)
out = os.path.join(OUT_DIR, OUT_NAME)
objs = [c for _, c in containers]
try:
    if App.GuiUp:
        import ImportGui
        ImportGui.export(objs, out)
    else:
        import Import
        Import.export(objs, out)
    print("Montaj STEP kaydedildi: %s" % out)
except Exception as e:
    warn("STEP kaydedilemedi: %s" % e)
# DUZ (tek seviye, dunya koordinatli) STEP: her parca ayri katı/kompozit, ic ice montaj yok
try:
    fdoc = App.newDocument("FAX_Montaj_duz")
    fobjs = []
    for n, w in worlds:
        fo = fdoc.addObject("Part::Feature", n)
        fo.Shape = w
        set_color(fo, flat_colors.get(n))
        fobjs.append(fo)
    fdoc.recompute()
    out2 = os.path.join(OUT_DIR, "Montaj_duz.step")
    if App.GuiUp:
        import ImportGui
        ImportGui.export(fobjs, out2)
    else:
        import Import
        Import.export(fobjs, out2)
    print("Duz STEP kaydedildi: %s" % out2)
    pdir = os.path.join(OUT_DIR, "Montaj_parcalar")
    os.makedirs(pdir, exist_ok=True)
    for i, fo in enumerate(fobjs, 1):
        fn = os.path.join(pdir, "%03d_%s.step" % (i, fo.Label))
        if App.GuiUp:
            ImportGui.export([fo], fn)
        else:
            Import.export([fo], fn)
    print("Parca STEP dosyalari (dunya koordinatli): %s" % pdir)
except Exception as e:
    warn("Duz STEP kaydedilemedi: %s" % e)
try:
    doc.saveAs(os.path.join(OUT_DIR, "FAX_Montaj.FCStd"))
except Exception as e:
    warn("FCStd kaydedilemedi: %s" % e)

# ------------------------------------------------------------------ KONTROL
print("\n===== SINIR KUTULARI (mm) =====")
for n, s in worlds:
    b = s.BoundBox
    print("%-28s X[%9.2f,%9.2f] Y[%9.2f,%9.2f] Z[%9.2f,%9.2f]" % (n, b.XMin, b.XMax, b.YMin, b.YMax, b.ZMin, b.ZMax))

print("\n===== KESISEN PARCA CIFTLERI (hacim > 0.1 mm3) =====")
res = []
for (n1, s1), (n2, s2) in itertools.combinations(worlds, 2):
    if n1.startswith("Palet_pabucu_") and n2.startswith("Palet_pabucu_"):
        continue
    b1, b2 = s1.BoundBox, s2.BoundBox
    if not b1.intersect(b2):
        continue
    try:
        cm = s1.common(s2)
        v = cm.Volume
    except Exception as e:
        warn("common basarisiz: %s - %s (%s)" % (n1, n2, e))
        continue
    if v > 0.1:
        c = cm.BoundBox.Center
        res.append((v, n1, n2, c))
res.sort(key=lambda t: -t[0])
for v, n1, n2, c in res:
    print("%-26s x %-26s %12.2f mm3  yaklasik (%.1f, %.1f, %.1f)" % (n1, n2, v, c.x, c.y, c.z))
if not res:
    print("kesisen cift yok")
print("\n%d uyari" % len(warns))
for w in warns:
    print(" - " + w)
