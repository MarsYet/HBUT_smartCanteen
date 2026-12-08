# 证据编号: A-01
# 目的: 启动数据服务并取得 run_id
# 工作目录: <工程根>\TeachingKit
# 环境: Python 3.12.10 / data_service datasets v2 / 提交号 <commit>
# 时间: YYYY-MM-DD HH:MM:SS
$ python -m data_service
    exit=0  stdout: run_id=<run_id>  dataset=v2
$ curl -s http://127.0.0.1:18140/api/v2/state -o evidence/A/<run_id>/raw/state.json
    exit=0  http=200  bytes=<n>
# 关键输出: run_id=<run_id>, dashboard=http://127.0.0.1:18140/
# 复现人/时间: <姓名> YYYY-MM-DD HH:MM
