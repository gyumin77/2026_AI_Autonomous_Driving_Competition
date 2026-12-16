#!/usr/bin/env bash
set -u

WORKSPACE="/home/yunsu/autonomous/AI_driving"
SESSION_NAME="ai_obstacle"

# 각 노드 실행 명령
COMMANDS=(
  "ros2 run camera_perception_pkg image_publisher_node --ros-args -p cam_num:=2 -p logger:=true"
  "ros2 run camera_perception_pkg yolov8_node --ros-args -p model:=/home/yunsu/autonomous/AI_driving/0208best.pt -p device:=cuda:0 -p threshold:=0.08"
  "ros2 run camera_perception_pkg lane_info_extractor_node"
  "ros2 run decision_making_pkg path_planner_node"
  "ros2 run camera_perception_pkg car_detector_node"
  "ros2 run camera_perception_pkg traffic_light_detector_node"
  "ros2 run decision_making_pkg obstacle_motion_planner_node"
  "ros2 run serial_communication_pkg serial_sender_node"
)

TITLES=(
  "IMAGE"
  "YOLOV8"
  "LANE"
  "PATH"
  "CAR"
  "TRAFFIC"
  "OBSTACLE_MOTION"
  "SERIAL"
)

# 기존 동일 세션 종료
tmux kill-session -t "$SESSION_NAME" 2>/dev/null || true

# 새 세션 생성
tmux new-session -d -s "$SESSION_NAME" -n "OBSTACLE"
PANE_IDS=("$(tmux display-message -p -t "$SESSION_NAME:0.0" '#{pane_id}')")

# 총 8개 패널 생성
for _ in 1 2 3 4 5 6 7; do
  PANE_IDS+=("$(tmux split-window -t "$SESSION_NAME:0" -P -F '#{pane_id}')")
  tmux select-layout -t "$SESSION_NAME:0" tiled >/dev/null
 done

# 패널 제목 표시
tmux set-option -t "$SESSION_NAME" pane-border-status top
tmux set-option -t "$SESSION_NAME" pane-border-format ' #[bold]#{pane_title} '

TERM_VALUE="${TERM:-xterm-256color}"
DISPLAY_VALUE="${DISPLAY:-:0}"
XAUTHORITY_VALUE="${XAUTHORITY:-/home/yunsu/.Xauthority}"

for i in "${!COMMANDS[@]}"; do
  pane="${PANE_IDS[$i]}"
  title="${TITLES[$i]}"
  command="${COMMANDS[$i]}"

  tmux select-pane -t "$pane" -T "$title"

  full_command="exec env -i HOME=/home/yunsu USER=yunsu TERM='$TERM_VALUE' DISPLAY='$DISPLAY_VALUE' XAUTHORITY='$XAUTHORITY_VALUE' PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin bash --noprofile --norc -c 'source /opt/ros/humble/setup.bash && source /home/yunsu/autonomous/AI_driving/install/local_setup.bash && cd /home/yunsu/autonomous/AI_driving && exec $command'"

  tmux send-keys -t "$pane" "$full_command" Enter
 done

# SERIAL 패널을 선택한 채로 열기
SERIAL_PANE="${PANE_IDS[7]}"
tmux select-pane -t "$SERIAL_PANE"
tmux attach-session -t "$SESSION_NAME"
