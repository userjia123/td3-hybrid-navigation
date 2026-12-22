# 任务命令消息
string task_id
string task_type           # "patrol" or "transport"
string vehicle_name

# 巡检任务字段
TaskPoint[] points
uint32 total_rounds
float32 interval_sec

# 运输任务字段
TaskPoint[] destinations
string goods
float32 weight

# 通用字段
string created_by
time created_at
