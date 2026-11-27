# Multi-gas detector reading (4-gas confined-space monitor).
std_msgs/Header header
float32 ch4_lel_pct   # methane, % of lower explosive limit (alarm 10, danger 25)
float32 h2s_ppm       # hydrogen sulfide (alarm 10, danger 50)
float32 co_ppm        # carbon monoxide (alarm 35, danger 200)
float32 o2_pct        # oxygen, % volume (normal 20.9, alarm < 19.5)
