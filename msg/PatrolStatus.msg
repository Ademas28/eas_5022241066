# Status misi patroli yang dipublikasikan mission_manager
Header header
string  state           # IDLE / RUNNING / PAUSED / RETURNING / FINISHED / ABORTED
string  mode            # PATROL / PAUSE / RESUME / ABORT / HOME
int32   current_index   # indeks titik yang sedang dituju (-1 bila tidak ada)
string  current_name    # nama titik yang sedang dituju
int32   reached         # jumlah goal yang sudah tercapai (termasuk HOME)
int32   failed          # jumlah titik yang gagal
int32   total           # jumlah titik patroli (tanpa titik pulang)
float32 elapsed         # waktu sejak misi dimulai [s]
