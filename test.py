# -*- coding: utf-8 -*-
"""
钻爆法隧道智能通风模拟数据生成UI工具
- 独立PyQt5界面控制生成器
- 支持文件夹自定义、时长(≥300s)、开始/暂停/继续/停止
- 多线程生成，1Hz JSON文件
- 作者: 资深工业自动化系统工程师
- 版本: v1.1 (2025-11-13)
"""

import sys
import json
import time
import os
import random
from datetime import datetime, timedelta
from PyQt5.QtWidgets import (QApplication, QMainWindow, QVBoxLayout, QHBoxLayout, QWidget,
                             QLabel, QLineEdit, QPushButton, QSpinBox, QProgressBar, QTextEdit,
                             QFileDialog, QMessageBox, QGroupBox)
from PyQt5.QtCore import Qt, QThread, pyqtSignal, QTimer

# 传感器节点和正常范围 (从前脚本复用)
SENSORS = ['Q11', 'Q12', 'Q21', 'Q22', 'Q31', 'Q32']
NORMAL_RANGES = {
    'CO': (2.5, 3.5), 'PM1.0': (0.05, 0.15), 'PM2.5': (0.1, 0.3), 'PM10': (0.15, 0.45),
    'O2': (20.8, 21.2), 'Temp': (19.0, 21.0), 'Wind': (0.8, 1.2)
}
PHASES = [(0, 100, 'normal'), (100, 150, 'blast'), (150, 250, 'recovery'), (250, 300, 'normal')]

class GeneratorThread(QThread):
    """生成线程: 支持暂停/继续/停止"""
    data_generated = pyqtSignal(str, str)  # 文件名, 阶段
    progress_updated = pyqtSignal(int, int, str)  # 当前秒, 总秒, 状态
    log_message = pyqtSignal(str)

    def __init__(self, output_dir, duration):
        super().__init__()
        self.output_dir = output_dir
        self.duration = duration
        self.sec = 0
        self.paused = False
        self.stop_requested = False
        os.makedirs(self.output_dir, exist_ok=True)

    def get_normal_params(self):
        return {k: round(random.uniform(minv, maxv), 2) for k, (minv, maxv) in NORMAL_RANGES.items()}

    def get_blast_params(self):
        return {'CO': round(random.uniform(50, 55), 1), 'PM1.0': round(random.uniform(0.5, 1.0), 2),
                'PM2.5': round(random.uniform(1.0, 1.5), 2), 'PM10': round(random.uniform(1.5, 2.0), 2),
                'O2': round(random.uniform(18.5, 19.5), 1), 'Temp': round(random.uniform(24, 26), 1),
                'Wind': round(random.uniform(0.3, 0.7), 1)}

    def get_recovery_params(self, progress):
        blast = self.get_blast_params()
        normal_mean = {'CO': 3.0, 'PM1.0': 0.1, 'PM2.5': 0.2, 'PM10': 0.3, 'O2': 21.0, 'Temp': 20.0, 'Wind': 1.0}
        params = {k: round(max(0, blast[k] * (1 - progress) + normal_mean[k] * progress + random.uniform(-0.1, 0.1)), 2)
                  for k in normal_mean}
        return params

    def get_phase(self, sec):
        cycle_sec = sec % 300
        for start, end, phase in PHASES:
            if start <= cycle_sec < end:
                return phase
        return 'normal'

    def generate_json(self, sec):
        phase = self.get_phase(sec)
        cycle_sec = sec % 300  # 本周期内的秒数，用于恢复阶段进度计算
        sim_time = datetime.now() + timedelta(seconds=sec)
        timestamp = sim_time.isoformat()
        # 构建DTU风格数据载荷，兼容system.py的FileIngestor._try_parse_dtu解析
        d_payload = {}
        for sensor in SENSORS:
            if phase == 'blast':
                params = self.get_blast_params()
            elif phase == 'recovery':
                progress = min(1.0, (cycle_sec - 150) / 100.0) if 150 <= cycle_sec < 250 else 0
                params = self.get_recovery_params(progress)
            else:
                params = self.get_normal_params()
            # 将内部字段映射为 system.py 识别的指标：CO, O2, temp, dust, wind
            co = float(params.get('CO', 0))
            o2 = float(params.get('O2', 21.0))
            temp = float(params.get('Temp', 20.0))
            wind = float(params.get('Wind', 1.0))
            # 粉尘以 PM10 近似，若无则用 PM2.5 或 0
            dust = float(params.get('PM10', params.get('PM2.5', 0)))

            # 生成 DTU风格扁平键：Q11_CO、Q11_O2、Q11_temp、Q11_dust、Q11_wind
            d_payload[f"{sensor}_CO"] = round(co, 3)
            d_payload[f"{sensor}_O2"] = round(o2, 3)
            d_payload[f"{sensor}_temp"] = round(temp, 3)
            d_payload[f"{sensor}_dust"] = round(dust, 3)
            d_payload[f"{sensor}_wind"] = round(wind, 3)

        json_data = {
            'timestamp': timestamp,
            'd': d_payload  # system.py FileIngestor._try_parse_dtu 会读取此对象
        }
        filename = f"{self.output_dir}/sensor_data_{int(sim_time.timestamp() * 1000)}.json"
        try:
            with open(filename, 'w', encoding='utf-8') as f:
                json.dump(json_data, f, indent=4, ensure_ascii=False)
        except Exception as e:
            self.log_message.emit(f"文件写入失败: {e}")
            return None, phase
        return filename, phase

    def run(self):
        while self.sec < self.duration and not self.stop_requested:
            if self.paused:
                self.msleep(100)  # 暂停检查
                continue
            filename, phase = self.generate_json(self.sec)
            if filename:
                self.data_generated.emit(filename, phase)
                self.log_message.emit(f"生成 {filename} (秒 {self.sec}, 阶段: {phase})")
            self.progress_updated.emit(self.sec + 1, self.duration, phase)
            self.sec += 1
            self.msleep(1000)  # 1s间隔
        self.progress_updated.emit(self.duration, self.duration, 'completed')

class SimUIGenerator(QMainWindow):
    """主UI窗口"""
    def __init__(self):
        super().__init__()
        self.setWindowTitle("隧道通风模拟数据生成器 UI")
        self.setGeometry(100, 100, 600, 500)
        self.generator = None
        self.init_ui()

    def init_ui(self):
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        layout = QVBoxLayout(central_widget)

        # 文件夹组
        folder_group = QGroupBox("输出文件夹")
        folder_layout = QHBoxLayout(folder_group)
        self.folder_input = QLineEdit("simulated_data")
        self.folder_input.textChanged.connect(self.on_folder_changed)
        browse_btn = QPushButton("浏览")
        browse_btn.clicked.connect(self.browse_folder)
        folder_layout.addWidget(QLabel("路径:"))
        folder_layout.addWidget(self.folder_input)
        folder_layout.addWidget(browse_btn)
        layout.addWidget(folder_group)

        # 时长组
        duration_group = QGroupBox("模拟时长 (秒)")
        duration_layout = QHBoxLayout(duration_group)
        self.duration_spin = QSpinBox()
        self.duration_spin.setMinimum(300)
        self.duration_spin.setMaximum(3600)
        self.duration_spin.setSingleStep(60)
        self.duration_spin.setValue(300)
        duration_layout.addWidget(QLabel("时长:"))
        duration_layout.addWidget(self.duration_spin)
        duration_layout.addStretch()
        layout.addWidget(duration_group)

        # 控制按钮组
        control_group = QGroupBox("控制")
        control_layout = QHBoxLayout(control_group)
        self.start_btn = QPushButton("开始")
        self.start_btn.clicked.connect(self.start_generation)
        self.pause_btn = QPushButton("暂停")
        self.pause_btn.clicked.connect(self.pause_generation)
        self.resume_btn = QPushButton("继续")
        self.resume_btn.clicked.connect(self.resume_generation)
        self.stop_btn = QPushButton("停止")
        self.stop_btn.clicked.connect(self.stop_generation)
        control_layout.addWidget(self.start_btn)
        control_layout.addWidget(self.pause_btn)
        control_layout.addWidget(self.resume_btn)
        control_layout.addWidget(self.stop_btn)
        layout.addWidget(control_group)

        # 进度组
        progress_group = QGroupBox("进度")
        progress_layout = QVBoxLayout(progress_group)
        self.progress_bar = QProgressBar()
        self.progress_bar.setMaximum(300)  # 初始
        self.status_label = QLabel("就绪")
        progress_layout.addWidget(self.progress_bar)
        progress_layout.addWidget(self.status_label)
        layout.addWidget(progress_group)

        # 日志组
        log_group = QGroupBox("日志")
        log_layout = QVBoxLayout(log_group)
        self.log_text = QTextEdit()
        self.log_text.document().setMaximumBlockCount(100)  # 限制日志行数
        log_layout.addWidget(self.log_text)
        layout.addWidget(log_group)

        self.update_buttons_state()  # 初始禁用

    def on_folder_changed(self):
        if os.path.exists(self.folder_input.text()):
            self.log_text.append("文件夹有效")

    def browse_folder(self):
        dir_path = QFileDialog.getExistingDirectory(self, "选择输出文件夹")
        if dir_path:
            self.folder_input.setText(dir_path)

    def start_generation(self):
        output_dir = self.folder_input.text()
        duration = self.duration_spin.value()
        if not os.path.exists(output_dir):
            os.makedirs(output_dir, exist_ok=True)
        self.generator = GeneratorThread(output_dir, duration)
        self.generator.data_generated.connect(self.on_data_generated)
        self.generator.progress_updated.connect(self.on_progress_updated)
        self.generator.log_message.connect(self.on_log_message)
        self.generator.start()
        self.update_buttons_state()
        self.log_text.append(f"开始生成: {output_dir}, 时长 {duration}s")

    def pause_generation(self):
        if self.generator and self.generator.isRunning():
            self.generator.paused = True
            self.update_buttons_state()
            self.log_text.append("暂停生成")

    def resume_generation(self):
        if self.generator and self.generator.isRunning():
            self.generator.paused = False
            self.update_buttons_state()
            self.log_text.append("继续生成")

    def stop_generation(self):
        if self.generator and self.generator.isRunning():
            self.generator.stop_requested = True
            self.generator.wait(2000)  # 等待停止
            self.generator = None
            self.progress_bar.setValue(0)
            self.status_label.setText("已停止")
            self.update_buttons_state()
            self.log_text.append("停止生成")

    def on_data_generated(self, filename, phase):
        self.log_text.append(f"文件生成: {filename} (阶段: {phase})")

    def on_progress_updated(self, current, total, phase):
        self.progress_bar.setMaximum(total)
        self.progress_bar.setValue(current)
        self.status_label.setText(f"{phase}阶段 - {current}/{total}s")

    def on_log_message(self, msg):
        self.log_text.append(msg)

    def update_buttons_state(self):
        running = bool(self.generator and self.generator.isRunning())
        paused = bool(self.generator and getattr(self.generator, "paused", False))
        self.start_btn.setEnabled(not running)
        self.pause_btn.setEnabled(running and not paused)
        self.resume_btn.setEnabled(running and paused)
        self.stop_btn.setEnabled(running)

def main():
    app = QApplication(sys.argv)
    app.setApplicationName("模拟数据生成UI")
    window = SimUIGenerator()
    window.show()
    sys.exit(app.exec_())

if __name__ == "__main__":
    main()