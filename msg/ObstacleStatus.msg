# Status rintangan terdekat hasil olahan /scan oleh safety_monitor
Header header
float32 distance        # jarak rintangan terdekat [m] (inf bila tidak ada)
float32 angle           # sudut rintangan terdekat relatif base_scan [rad], 0 = depan, CCW positif
float32 front_distance  # jarak terdekat pada sektor depan (+-front_half_angle) [m]
uint8   level           # 0 = SAFE, 1 = WARNING, 2 = DANGER
string  level_name      # "SAFE" / "WARNING" / "DANGER"
bool    blocking        # true bila safety_monitor sedang menahan gerak maju

uint8 SAFE=0
uint8 WARNING=1
uint8 DANGER=2
