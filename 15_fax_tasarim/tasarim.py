"""FAX tasarımının ölçüleri ve malzeme varsayımları (CAD: mm, Z yukarı, +X ön/kamera).

Modelin kökü (base_link) tahrik/boşta tambur eksenlerinin yüksekliğindedir (CAD Z=30 mm),
eski modelle aynı kural. Simde +Y = sol (ROS kuralı). CAD'deki "SAG" parçalar +Y tarafında
durduğu için simde SOL palet olur; adlandırmayı CAD'in kendi etiketinden değil konumdan aldım.
"""
MM = 1e-3
AXLE_Z = 30.0            # mm, tambur ekseni (base_link orijini)
DRUM_X = 220.0           # mm, tambur eksenlerinin x konumu (+: ön / boşta, -: arka / tahrikli)
TRACK_Y = 164.5          # mm, palet orta düzlemi
TRACK_WIDTH = 45.0       # mm
DRUM_R = 35.0            # mm
BELT_T = 4.0             # mm, palet kalınlığı
ROLL_R = DRUM_R + BELT_T          # 39 mm, yere değen dış yarıçap
PITCH_R = DRUM_R + BELT_T / 2     # 37 mm, palet hızını belirleyen etkin yarıçap (varsayım)
CHAMBER_X = 115.0        # mm, oda merkezleri (A arka, B ön)
GASKET = 220.0           # mm, conta dış ölçüsü (kare)
GASKET_BOTTOM_Z = -14.0  # mm, CAD'de conta alt yüzü (palet yere değen noktası -9 mm)
CONTA_PAYI = 2.0         # mm, simde conta alt yüzü yerden bu kadar yukarıda (conta sıkışmış kabulü)

# CAD adı -> (sim bağlantısı, yoğunluk kg/m³ ya da sabit kütle kg).
# Kütleler ÖLÇÜLMEDİ: baskı parçaları için dolgu dahil etkin 1000 kg/m³ (önceki CATIA
# analizindeki geçici değerle aynı). Motor/fan/kamera sabit kütle varsayımı.
DENSITY = {
    "printed": 1000.0, "foam": 500.0, "rubber": 1100.0, "steel": 7850.0, "alu": 2700.0,
}
PART_MATERIAL = {
    "Alt_sasi": "printed", "Ust_kapak": "printed", "Oda": "printed", "Kamera_kulesi": "printed",
    "Tambur": "printed", "Motor_braketi": "printed",
    "Oda_conta": "foam", "Palet_bandi": "rubber", "Kayis_GT2": "rubber",
    "Mil": "steel", "Kasnak": "alu",
}
FIXED_MASS = {          # kg, parça başına (varsayım — veri sayfasından düzelt)
    "Motor_36GP": 0.25, "Fan": 0.20, "Kamera_modulu": 0.045,
}
