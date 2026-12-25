#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import threading
import time
import subprocess
import queue
import glob
from flask import Flask, render_template, Response, jsonify, send_file

# ----------------------------- 配置 -----------------------------
SORTING_SCRIPT_PATH = "/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/dofbot_component_sorting/main.py"
ROS2_SETUP_PATH = "/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/ros2_ws/install/setup.bash"
SORTING_OUTPUT_DIR = "/home/HwHiAiUser/E2ESamples/src/E2E-Sample/ros2_robot_arm/dofbot_component_sorting/dofbot_component_sorting/output"

# 全局变量
sorting_process = None
sorting_log_queue = queue.Queue()
sorting_running = False
sorting_finished = False

app = Flask(__name__)
app.config['SEND_FILE_MAX_AGE_DEFAULT'] = 0

# ----------------------------- 分拣相关函数 -----------------------------
def read_sorting_output(process, log_queue):
    """后台线程：读取分拣程序的所有输出"""
    global sorting_running, sorting_finished
    
    def read_stream(stream):
        for line in iter(stream.readline, b''):
            if line:
                log_queue.put(line.decode('utf-8', errors='replace').rstrip())
    
    stdout_thread = threading.Thread(target=read_stream, args=(process.stdout,), daemon=True)
    stderr_thread = threading.Thread(target=read_stream, args=(process.stderr,), daemon=True)
    
    stdout_thread.start()
    stderr_thread.start()
    
    process.wait()
    stdout_thread.join()
    stderr_thread.join()
    
    sorting_running = False
    sorting_finished = True
    log_queue.put(f"\n✅ 分拣程序已结束，退出码：{process.returncode}")

@app.route('/start_sorting', methods=['POST'])
def start_sorting():
    """启动分拣程序"""
    global sorting_process, sorting_running, sorting_finished, sorting_log_queue
    
    if sorting_running:
        return jsonify({"status": "error", "message": "分拣程序正在运行中"})
    
    # 清空日志队列
    while not sorting_log_queue.empty():
        sorting_log_queue.get()
    
    # 启动分拣程序
    try:
        cmd = f"""
        source {ROS2_SETUP_PATH}
        cd {os.path.dirname(SORTING_SCRIPT_PATH)}
        python3 {os.path.basename(SORTING_SCRIPT_PATH)}
        """
        
        sorting_process = subprocess.Popen(
            ["bash", "-c", cmd],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            cwd=os.path.dirname(SORTING_SCRIPT_PATH)
        )
        
        output_thread = threading.Thread(
            target=read_sorting_output,
            args=(sorting_process, sorting_log_queue),
            daemon=True
        )
        output_thread.start()
        
        sorting_running = True
        sorting_finished = False
        print("✅ 分拣程序已启动")
        return jsonify({"status": "ok"})
    
    except Exception as e:
        print(f"❌ 启动分拣程序失败：{e}")
        import traceback
        traceback.print_exc()
        return jsonify({"status": "error", "message": str(e)}), 500

@app.route('/get_sorting_log')
def get_sorting_log():
    """获取最新的分拣日志"""
    logs = []
    while not sorting_log_queue.empty():
        logs.append(sorting_log_queue.get())
    return jsonify({
        "logs": logs,
        "running": sorting_running,
        "finished": sorting_finished
    })

@app.route('/stop_sorting', methods=['POST'])
def stop_sorting():
    """停止分拣程序"""
    global sorting_process, sorting_running, sorting_finished
    
    if not sorting_running:
        return jsonify({"status": "error", "message": "没有正在运行的分拣程序"})
    
    if sorting_process is not None:
        try:
            sorting_process.terminate()
            sorting_process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            sorting_process.kill()
            sorting_process.wait()
    
    sorting_running = False
    sorting_finished = True
    sorting_log_queue.put("\n❌ 用户手动停止了分拣程序")
    
    return jsonify({"status": "ok"})

@app.route('/get_latest_image')
def get_latest_image():
    """获取最新的分拣分析照片"""
    # 找到output目录下所有round_xx_analyze.jpg文件
    image_files = glob.glob(os.path.join(SORTING_OUTPUT_DIR, "round_*_analyze.jpg"))
    if not image_files:
        # 返回默认黑色图片
        return send_file("static/default.jpg", mimetype='image/jpeg')
    
    # 按修改时间排序，取最新的
    latest_image = max(image_files, key=os.path.getmtime)
    return send_file(latest_image, mimetype='image/jpeg')

# ----------------------------- Web接口 -----------------------------
@app.route('/')
def index():
    return render_template('index.html')

if __name__ == '__main__':
    # 创建static目录
    os.makedirs("static", exist_ok=True)
    
    # 创建默认黑色图片
    import cv2
    import numpy as np
    default_img = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.putText(default_img, "电子元件智能分拣系统", (160, 200), 
               cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
    cv2.putText(default_img, "点击开始分拣", (240, 260), 
               cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.imwrite("static/default.jpg", default_img)
    
    app.run(host='0.0.0.0', port=5000, debug=False, threaded=True)
