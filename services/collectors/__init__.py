"""수집기: ROS2 토픽을 받아 중앙 PostgreSQL(이 PC 10.10.0.4, DB `cell`)에 쌓는다. Isaac 시뮬과 따로 돈다.

cell 수집기(collector.py): 운영 셀 PC(10.10.0.2)가 도메인 177로 내는 레일 셀 토픽 → runs·step_results·wheel_results·events
"""
