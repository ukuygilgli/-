# -*- coding: utf-8 -*-
"""
钻爆法施工隧道智能通风控制系统 - 实时运行版

主要功能:
- 5档环境质量评估体系
- 5段掘进里程精细控制
- AHP权重优化算法
- 双重一票否决安全机制
- 6传感器网络实时监测（RS485/Modbus RTU）
- 多参数曲线可视化
- 风机功耗监控
- 主扇三级阶梯控制
- 双阈值模式切换
- PLC通信控制（Modbus TCP）
"""

import sys
import numpy as np
import pandas as pd
import os
import json
import random
import threading
import queue
from datetime import datetime, timedelta
import glob
import shutil
from typing import Optional
from PyQt5.QtWidgets import (QApplication, QMainWindow, QHBoxLayout, QVBoxLayout, QFormLayout,
                             QWidget, QLineEdit, QComboBox, QPushButton, QLabel, QTableWidget,
                             QTableWidgetItem, QProgressBar, QSplitter, QMessageBox, QHeaderView,
                             QGroupBox, QSlider, QDialog, QTabWidget, QFileDialog, QTextEdit,
                             QCheckBox, QSpinBox, QDoubleSpinBox, QSizePolicy, QGridLayout,
                             QScrollArea)

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont, QColor, QPalette, QIntValidator, QDoubleValidator

import matplotlib

matplotlib.use('Qt5Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
import matplotlib.dates as mdates

import warnings

warnings.filterwarnings("ignore", category=UserWarning, module="matplotlib")
warnings.filterwarnings("ignore", message=".*figure layout has changed to tight.*")

# 配置matplotlib支持中文
matplotlib.rcParams['font.sans-serif'] = ['SimHei', 'DejaVu Sans', 'Arial']
matplotlib.rcParams['font.serif'] = ['SimSun', 'DejaVu Serif']
plt.rcParams['font.family'] = 'SimHei'
plt.rcParams['axes.unicode_minus'] = False

# ==================== 通信模块导入 ====================
try:
    import serial
    SERIAL_AVAILABLE = True
except ImportError:
    print("⚠ 警告: pyserial未安装，传感器通信功能将不可用")
    SERIAL_AVAILABLE = False

try:
    import modbus_tk
    import modbus_tk.defines as cst
    from modbus_tk import modbus_rtu
    import modbus_tk.modbus_tcp as modbus_tcp
    MODBUS_AVAILABLE = True
except ImportError:
    print("⚠ 警告: modbus-tk未安装，PLC通信功能将不可用")
    MODBUS_AVAILABLE = False

# ==================== 核心配置和算法 ====================

# 定义6个传感器位置网络
SENSOR_NETWORK = {
    'Q11': {'location': '掌子面右侧', 'description': '掌子面处右侧传感器'},
    'Q12': {'location': '掌子面左侧', 'description': '掌子面处左侧传感器'},
    'Q21': {'location': '防水层台架右侧', 'description': '防水层台架处右侧传感器'},
    'Q22': {'location': '防水层台架左侧', 'description': '防水层台架处左侧传感器'},
    'Q31': {'location': '衬砌台车后右侧', 'description': '衬砌台车后右侧传感器'},
    'Q32': {'location': '衬砌台车后左侧', 'description': '衬砌台车后左侧传感器'}
}

# ==================== 风机配置（6台风机完整配置） ====================
# 根据技术方案:斜井洞口2台主风机+正洞口4台子风机
FAN_NETWORK = {
    # 斜井洞口主风机（2台200kW cotefa牌离心风机）
    'M1': {
        'name': '主风机1号',
        'location': '斜井洞口',
        'type': '离心式',
        'brand': 'cotefa',
        'rated_power': 200.0,  # kW - 额定功率
        'rated_frequency': 50.0,  # Hz - 额定频率
        'rated_speed': 2980,  # RPM - 额定转速
        'rated_airflow': 1200.0,  # m³/min - 额定风量
        'rated_pressure': 2340.0,  # Pa - 额定全压
        'status': 'running'  # running/standby/fault
    },
    'M2': {
        'name': '主风机2号',
        'location': '斜井洞口',
        'type': '离心式',
        'brand': 'cotefa',
        'rated_power': 200.0,
        'rated_frequency': 50.0,
        'rated_speed': 2980,
        'rated_airflow': 1200.0,
        'rated_pressure': 2340.0,
        'status': 'running'  # 运行中（与M1主风机状态一致）
    },
    
    # 正洞口风仓子风机（4台轴流式风机）
    'S1': {
        'name': '子风机1号',
        'location': '正洞口风仓',
        'type': '轴流式',
        'rated_power': 75.0,
        'rated_frequency': 50.0,
        'rated_speed': 1450,
        'rated_airflow': 600.0,
        'rated_pressure': 800.0,
        'status': 'running'
    },
    'S2': {
        'name': '子风机2号',
        'location': '正洞口风仓',
        'type': '轴流式',
        'rated_power': 110.0,
        'rated_frequency': 50.0,
        'rated_speed': 1450,
        'rated_airflow': 900.0,
        'rated_pressure': 1000.0,
        'status': 'running'
    },
    'S3': {
        'name': '子风机3号',
        'location': '正洞口风仓',
        'type': '轴流式',
        'rated_power': 75.0,
        'rated_frequency': 50.0,
        'rated_speed': 1450,
        'rated_airflow': 600.0,
        'rated_pressure': 800.0,
        'status': 'running'
    },
    'S4': {
        'name': '子风机4号',
        'location': '正洞口风仓',
        'type': '轴流式',
        'rated_power': 110.0,
        'rated_frequency': 50.0,
        'rated_speed': 1450,
        'rated_airflow': 900.0,
        'rated_pressure': 1000.0,
        'status': 'running'
    }
}

# 风机功率参数（保留用于兼容性）
FAN_POWER_CONFIG = {
    'rated_power': 200.0,  # kW - 主风机额定功率
    'rated_frequency': 50.0,  # Hz - 额定频率
    'sub_fan_rated_power': 75.0,  # kW - 子风机额定功率
    'standby_power': 5.0,  # kW - 待机功率
    'dead_zone': 3.0,  # Hz - 频率变化死区
    'data_acquisition_frequency': 1.0  # Hz - 数据采集频率(1Hz=每秒1次)
}


# 系统运行模式
SYSTEM_MODES = {
    'environmental': '环保模式',
    'energy_saving': '节能模式'
}

# 运行模式阈值配置
MODE_THRESHOLDS = {
    'environmental': {
        'CO': {'max': 15},  # 严格标准
        'dust': {'max': 2},
        'temp': {'max': 25},
        'O2': {'min': 20},
        'wind_min': 0.5
    },
    'energy_saving': {
        'CO': {'max': 20},  # 放宽标准
        'dust': {'max': 3},
        'temp': {'max': 28},
        'O2': {'min': 19.5},
        'wind_min': 0.3
    }
}

# 权限级别
PERMISSION_LEVELS = {
    'advanced': '高级权限',
    'intermediate': '中级权限',
    'basic': '低级权限'
}

# 权限功能映射
PERMISSION_FEATURES = {
    'advanced': ['threshold_settings', 'mode_switch', 'manual_auto_switch'],
    'intermediate': ['mode_switch', 'manual_auto_switch'],
    'basic': ['manual_auto_switch']
}

# 主风机压力联动配置
PRESSURE_SENSOR_CONFIG = {
    # 主风机三级阶梯控制阈值
    'normal_pressure_min': 0.15,  # MPa - 正常压力下限（Pbase）
    'emergency_pressure_min': 0.10,  # MPa - 紧急压力下限（Palert）
    'pressure_multiplier': 1.5,  # 压力不足时频率倍数
    
    # 压力传感器硬件配置（2个）
    'sensors': {
        'P1': {
            'address': 7,  # Modbus从站地址
            'location': '风仓内压力测点1',
            'type': 'RS485',
            'protocol': 'Modbus RTU',
            'register_address': 0,  # 压力值寄存器地址
            'range_min': 0.0,  # MPa - 测量下限
            'range_max': 0.25,  # MPa - 测量上限
            'unit': 'MPa',
            'description': '风仓内空气压力传感器1'
        },
        'P2': {
            'address': 8,  # Modbus从站地址
            'location': '风仓内压力测点2',
            'type': 'RS485',
            'protocol': 'Modbus RTU',
            'register_address': 0,  # 压力值寄存器地址
            'range_min': 0.0,  # MPa - 测量下限
            'range_max': 0.25,  # MPa - 测量上限
            'unit': 'MPa',
            'description': '风仓内空气压力传感器2'
        }
    }
}

# 不同位置的特定风速标准
LOCATION_STANDARDS = {
    'Q11': {'wind_min': 0.5},  # 掌子面风速要求更高
    'Q12': {'wind_min': 0.5},
    'Q21': {'wind_min': 0.3},
    'Q22': {'wind_min': 0.3},
    'Q31': {'wind_min': 0.3},
    'Q32': {'wind_min': 0.3}
}

# 掘进里程对应的风机满负荷配置（5段）- 根据技术方案表6-2至6-6
MILEAGE_LOAD_CONFIG = {
    '0-300m': 0.4,    # 40%满负荷 - 初期
    '300-800m': 0.7,  # 70%满负荷 - 前期
    '800-1300m': 0.84, # 84%满负荷 - 中期
    '1300-1800m': 0.9, # 90%满负荷 - 后期
    '1800-2100m': 0.98  # 98%满负荷 - 末期
}

# 基础档位频率配置（对应各里程段）- 根据技术方案表6-2至6-6
BASE_FREQUENCY_CONFIG = {
    '0-300m': 20,    # Hz - 初期基础频率 (20Hz/40%)
    '300-800m': 35,  # Hz - 前期基础频率 (35Hz/70%)
    '800-1300m': 42, # Hz - 中期基础频率 (42Hz/84%)
    '1300-1800m': 45, # Hz - 后期基础频率 (45Hz/90%)
    '1800-2100m': 50  # Hz - 末期基础频率 (50Hz/98%)
}

# ==================== 环境等级与频率区间映射表（根据技术方案表6-2至6-6） ====================
# 说明：
# - Q值范围决定环境等级（1-5级，等级越高环境越好）
# - 每个里程段+环境等级组合，对应一个频率区间或固定频率值
# - 频率区间格式：(min_freq, max_freq)，如果min=max则为固定值
# - 环境等级1（劣）：Q∈[0.00, 0.20]，环境最差，频率最高
# - 环境等级5（优）：Q∈[0.80, 1.00]，环境最好，频率最低

ENVIRONMENT_LEVEL_FREQUENCY_MAP = {
   
    '0-300m': {
        'base_freq': 20,  # 20Hz (40%满负荷)
        'levels': {
            1: {'Q_range': (0.00, 0.20), 'freq_range': (20, 20), 'desc': '劣'},  # 单值
            2: {'Q_range': (0.20, 0.40), 'freq_range': (16, 20), 'desc': '中下'},
            3: {'Q_range': (0.40, 0.60), 'freq_range': (12, 16), 'desc': '中等'},
            4: {'Q_range': (0.60, 0.80), 'freq_range': (8, 12), 'desc': '良'},
            5: {'Q_range': (0.80, 1.00), 'freq_range': (4, 8), 'desc': '优'}
        }
    },
    
    # 300-800m段（前期，70%满负荷，表6-3）
    '300-800m': {
        'base_freq': 35,  # 35Hz (70%满负荷)
        'levels': {
            1: {'Q_range': (0.00, 0.20), 'freq_range': (35, 35), 'desc': '劣'},    # 单值35Hz
            2: {'Q_range': (0.20, 0.40), 'freq_range': (31, 35), 'desc': '中下'},
            3: {'Q_range': (0.40, 0.60), 'freq_range': (28, 31), 'desc': '中等'},
            4: {'Q_range': (0.60, 0.80), 'freq_range': (25, 28), 'desc': '良'},
            5: {'Q_range': (0.80, 1.00), 'freq_range': (22, 22), 'desc': '优'}     # 单值22Hz
        }
    },
    
    # 800-1300m段（中期，84%满负荷，表6-4）
    '800-1300m': {
        'base_freq': 42,  # 42Hz (84%满负荷)
        'levels': {
            1: {'Q_range': (0.00, 0.20), 'freq_range': (42, 42), 'desc': '劣'},    # 单值42Hz
            2: {'Q_range': (0.20, 0.40), 'freq_range': (38, 42), 'desc': '中下'},
            3: {'Q_range': (0.40, 0.60), 'freq_range': (35, 38), 'desc': '中等'},
            4: {'Q_range': (0.60, 0.80), 'freq_range': (32, 35), 'desc': '良'},
            5: {'Q_range': (0.80, 1.00), 'freq_range': (29, 29), 'desc': '优'}     # 单值29Hz
        }
    },
    
    # 1300-1800m段（后期，90%满负荷，表6-5）
    '1300-1800m': {
        'base_freq': 45,  # 45Hz (90%满负荷)
        'levels': {
            1: {'Q_range': (0.00, 0.20), 'freq_range': (45, 45), 'desc': '劣'},    # 单值45Hz
            2: {'Q_range': (0.20, 0.40), 'freq_range': (41, 45), 'desc': '中下'},
            3: {'Q_range': (0.40, 0.60), 'freq_range': (38, 41), 'desc': '中等'},
            4: {'Q_range': (0.60, 0.80), 'freq_range': (35, 38), 'desc': '良'},
            5: {'Q_range': (0.80, 1.00), 'freq_range': (32, 32), 'desc': '优'}     # 单值32Hz
        }
    },
    
    # 1800-2100m段（末期，98%满负荷，表6-6）
    '1800-2100m': {
        'base_freq': 50,  # 50Hz (98%满负荷)
        'levels': {
            1: {'Q_range': (0.00, 0.20), 'freq_range': (49, 49), 'desc': '劣'},    # 单值49Hz
            2: {'Q_range': (0.20, 0.40), 'freq_range': (45, 49), 'desc': '中下'},
            3: {'Q_range': (0.40, 0.60), 'freq_range': (42, 45), 'desc': '中等'},
            4: {'Q_range': (0.60, 0.80), 'freq_range': (39, 42), 'desc': '良'},
            5: {'Q_range': (0.80, 1.00), 'freq_range': (36, 36), 'desc': '优'}     # 单值36Hz
        }
    }
}

# 预设权重配置（CO、温度、O2、粉尘、风速）
PRESET_WEIGHTS = {
    "标准模式(AHP权重)": [0.484, 0.229, 0.147, 0.045, 0.095],
    "爆破作业模式": [0.550, 0.150, 0.150, 0.050, 0.100],
    "粉尘控制模式": [0.300, 0.200, 0.200, 0.150, 0.150],
    "高温环境模式": [0.400, 0.350, 0.100, 0.050, 0.100],
    "节能运行模式": [0.450, 0.200, 0.150, 0.100, 0.100]
}

# 环境等级描述（5档）
LEVEL_DESCRIPTIONS = {
    1: "劣 - 环境恶劣，需立即强化通风，可能需要人员撤离",
    2: "中下 - 环境质量较差，需加强通风力度",
    3: "中等 - 环境质量中等，维持正常通风运行",
    4: "良 - 环境质量较好，可适度降低通风负荷",
    5: "优 - 环境质量优秀，采用节能通风模式"
}

# 环境质量分数区间（5档体系）
QUALITY_SCORE_RANGES = {
    1: {'min': 0.0, 'max': 0.3, 'desc': '劣'},
    2: {'min': 0.3, 'max': 0.5, 'desc': '中下'},
    3: {'min': 0.5, 'max': 0.7, 'desc': '中等'},
    4: {'min': 0.7, 'max': 0.9, 'desc': '良'},
    5: {'min': 0.9, 'max': 1.0, 'desc': '优'}
}

# 智能权重调整规则（顺序：CO、温度、O2、粉尘、风速）
INTELLIGENT_WEIGHT_RULES = {
    "co_high": {"condition": lambda data: data['CO'] > 30, "weights": [0.550, 0.150, 0.150, 0.050, 0.100],
                "reason": "CO浓度偏高，启用爆破作业模式"},
    "dust_high": {"condition": lambda data: data['dust'] > 5, "weights": [0.300, 0.200, 0.200, 0.150, 0.150],
                  "reason": "粉尘浓度偏高，启用粉尘控制模式"},
    "temp_high": {"condition": lambda data: data['temp'] > 27, "weights": [0.400, 0.350, 0.100, 0.050, 0.100],
                  "reason": "温度偏高，启用高温环境模式"},
    "o2_low": {"condition": lambda data: data['O2'] < 20.5, "weights": [0.450, 0.200, 0.200, 0.050, 0.100],
               "reason": "氧气浓度偏低，增强通风"},
    "wind_low": {"condition": lambda data: data['wind'] < 0.4, "weights": [0.450, 0.200, 0.150, 0.050, 0.150],
                 "reason": "风速偏低，增强通风效率"},
    "default": {"condition": lambda data: True, "weights": [0.484, 0.229, 0.147, 0.045, 0.095],
                "reason": "环境正常，使用标准模式"}
}

# 环境标准阈值
ENVIRONMENT_STANDARDS = {
    'CO': {'max': 15, 'unit': 'ppm'},
    'O2': {'min': 20, 'max': 22, 'unit': '%'},
    'dust': {'max': 2, 'unit': 'mg/m3'},
    'wind': {'min': 0.3, 'unit': 'm/s'},
    'temp': {'max': 25, 'unit': '℃'}
}


# ==================== 传感器通信模块 ====================

class SensorCommunication:
    """
    传感器通信模块
    负责通过 RS485/Modbus RTU 读取6个传感器数据
    """
    
    def __init__(self, port='COM1', baudrate=9600):
        """
        初始化传感器通信
        
        Args:
            port: 串口号 (如 'COM1' 或 '/dev/ttyUSB0')
            baudrate: 波特率 (默认9600)
        """
        self.port = port
        self.baudrate = baudrate
        self.master = None
        self.is_connected = False
        self.data_queue = queue.Queue(maxsize=100)
        self.error_count = 0
        
        # 传感器配置 - 6个测点（Q11-Q32）
        # 每个传感器测量5个环境参数：CO、O2、温度、风速、粉尘
        self.sensors_config = {
            'Q11': {'address': 1, 'location': '掌子面右侧', 'params': ['CO', 'O2', '温度', '风速', '粉尘']},
            'Q12': {'address': 2, 'location': '掌子面左侧', 'params': ['CO', 'O2', '温度', '风速', '粉尘']},
            'Q21': {'address': 3, 'location': '防水层台架右侧', 'params': ['CO', 'O2', '温度', '风速', '粉尘']},
            'Q22': {'address': 4, 'location': '防水层台架左侧', 'params': ['CO', 'O2', '温度', '风速', '粉尘']},
            'Q31': {'address': 5, 'location': '衬砌台车后右侧', 'params': ['CO', 'O2', '温度', '风速', '粉尘']},
            'Q32': {'address': 6, 'location': '衬砌台车后左侧', 'params': ['CO', 'O2', '温度', '风速', '粉尘']},
        }
        
        # Modbus寄存器地址映射（需根据实际传感器手册调整）
        # 寄存器顺序：CO、O2、温度、风速、粉尘（共5个寄存器）
        self.register_map = {
            'CO': 0,      # 保持寄存器地址0
            'O2': 1,      # 保持寄存器地址1
            '温度': 2,    # 保持寄存器地址2
            '风速': 3,    # 保持寄存器地址3
            '粉尘': 4,    # 保持寄存器地址4
        }
        
    def connect(self):
        """建立串口连接"""
        if not SERIAL_AVAILABLE or not MODBUS_AVAILABLE:
            print("✗ 通信库未安装，无法连接传感器")
            return False
            
        try:
            self.serial_port = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                bytesize=8,
                parity='N',
                stopbits=1,
                timeout=1.0
            )
            self.master = modbus_rtu.RtuMaster(self.serial_port)
            self.master.set_timeout(2.0)
            self.master.set_verbose(True)
            self.is_connected = True
            print(f"✓ 传感器串口连接成功: {self.port}")
            return True
        except Exception as e:
            print(f"✗ 传感器串口连接失败: {str(e)}")
            self.is_connected = False
            return False
    
    def disconnect(self):
        """关闭串口连接"""
        if hasattr(self, 'serial_port') and self.serial_port and self.serial_port.is_open:
            self.serial_port.close()
        self.is_connected = False
        print("传感器串口已关闭")
    
    def read_sensor_data(self, sensor_id):
        """
        读取单个传感器的所有参数
        
        Args:
            sensor_id: 传感器ID（如 'Q11'）
            
        Returns:
            dict: 传感器数据字典
        """
        if not self.is_connected:
            print(f"✗ 未连接到传感器")
            return None
        
        sensor_config = self.sensors_config.get(sensor_id)
        if not sensor_config:
            print(f"✗ 未知的传感器ID: {sensor_id}")
            return None
        
        try:
            # Modbus RTU 读取保持寄存器
            slave_address = sensor_config['address']
            start_address = 0
            register_count = 5  # 读取5个寄存器：CO、O2、温度、风速、粉尘
            
            response = self.master.execute(
                slave_address,
                cst.READ_HOLDING_REGISTERS,
                start_address,
                register_count
            )
            
            # 解析数据（需根据实际传感器的数据格式调整）
            # 寄存器顺序：CO、O2、温度、风速、粉尘
            data = {
                'sensor_id': sensor_id,
                'location': sensor_config['location'],
                'timestamp': datetime.now(),
                'CO': response[0] * 0.1,        # CO浓度 (ppm)
                'O2': response[1] * 0.1,        # O2浓度 (%)
                '温度': response[2] * 0.1,      # 温度 (℃)
                '风速': response[3] * 0.01,     # 风速 (m/s)
                '粉尘': response[4],            # 粉尘浓度 (mg/m³)
                'status': 'normal'
            }
            
            self.error_count = 0
            return data
            
        except Exception as e:
            self.error_count += 1
            print(f"✗ 读取传感器 {sensor_id} 失败: {str(e)}")
            
            return {
                'sensor_id': sensor_id,
                'location': sensor_config['location'],
                'timestamp': datetime.now(),
                'CO': None,
                'O2': None,
                '温度': None,
                '风速': None,
                '粉尘': None,
                'status': 'error',
                'error_msg': str(e)
            }
    
    def read_all_sensors(self):
        """
        读取所有6个传感器的数据
        
        Returns:
            dict: 所有传感器数据字典
        """
        all_data = {}
        for sensor_id in self.sensors_config.keys():
            data = self.read_sensor_data(sensor_id)
            if data:
                all_data[sensor_id] = data
            import time
            time.sleep(0.05)  # 50ms延迟避免总线冲突
        
        return all_data


# ==================== 文件投递JSON读取模块 ====================
class FileIngestor:
    """
    文件投递读取模块
    从指定目录读取JSON文件，解析为多传感器数据并返回给系统使用
    支持两类常见格式：
      - 简单列表/字典：包含 sensor_id, CO, O2, temp, dust, wind
      - DTU JSON上报：d 字段内包含形如 Q11_CO, Q11_TEMP 等键值
    """
    def __init__(self, watch_dir, archive_dir=None, pattern="*.json"):
        self.watch_dir = watch_dir
        self.archive_dir = archive_dir
        self.pattern = pattern
        if self.archive_dir:
            os.makedirs(self.archive_dir, exist_ok=True)

    @staticmethod
    def _normalize_metric_name(name):
        n = str(name).lower()
        if 'co' == n or n.endswith('_co'):
            return 'CO'
        if n in ('o2', 'o₂') or n.endswith('_o2'):
            return 'O2'
        if n in ('temp', 'temperature') or n.endswith('_temp') or '温' in n:
            return 'temp'
        if n in ('dust', 'pm', 'pm10', 'pm2.5') or n.endswith('_dust') or '尘' in n:
            return 'dust'
        if n in ('wind', 'speed', 'windspeed') or n.endswith('_wind') or '风速' in n:
            return 'wind'
        return None

    @staticmethod
    def _try_parse_simple(obj, out):
        """
        解析简单格式：dict 或 list[dict]
        期望字段：sensor_id, CO, O2, temp, dust, wind
        """
        records = obj if isinstance(obj, list) else [obj]
        for rec in records:
            if not isinstance(rec, dict):
                continue
            sensor_id = rec.get('sensor_id') or rec.get('id') or rec.get('sensor')
            if not sensor_id:
                continue
            try:
                data = {
                    'CO': float(rec.get('CO', rec.get('co', 0))),
                    'O2': float(rec.get('O2', rec.get('o2', 20))),
                    'temp': float(rec.get('temp', rec.get('temperature', 25))),
                    'dust': float(rec.get('dust', rec.get('pm', 0))),
                    'wind': float(rec.get('wind', rec.get('speed', 0.5))),
                }
                out[sensor_id] = data
            except Exception:
                continue
        return out

    @staticmethod
    def _try_parse_dtu(obj, out):
        """
        解析DTU JSON：顶层含 d 字段，内部键如 Q11_CO、Q11_TEMP
        """
        if not isinstance(obj, dict):
            return out
        d = obj.get('d')
        if not isinstance(d, dict):
            return out
        for key, value in d.items():
            # key 可能形如 Q11_CO
            try:
                parts = str(key).split('_')
                if len(parts) < 2:
                    continue
                sensor_id = parts[0]
                metric_raw = "_".join(parts[1:])
                metric = FileIngestor._normalize_metric_name(metric_raw)
                if metric is None:
                    continue
                if sensor_id not in out:
                    out[sensor_id] = {'CO': 0.0, 'O2': 20.0, 'temp': 25.0, 'dust': 0.0, 'wind': 0.5}
                out[sensor_id][metric] = float(value)
            except Exception:
                continue
        return out

    def read_latest_batch(self):
        """
        扫描目录读取所有匹配的JSON文件，汇总为 {sensor_id: {CO,O2,temp,dust,wind}} 字典
        成功解析后将文件移动到归档目录（若配置），否则保留以便排障
        """
        if not self.watch_dir or not os.path.isdir(self.watch_dir):
            return {}
        files = sorted(glob.glob(os.path.join(self.watch_dir, self.pattern)))
        if not files:
            return {}
        aggregated = {}
        for fp in files:
            try:
                with open(fp, 'r', encoding='utf-8') as f:
                    obj = json.load(f)
                # 尝试两种解析
                self._try_parse_simple(obj, aggregated)
                self._try_parse_dtu(obj, aggregated)
                # 归档或删除
                if self.archive_dir:
                    base = os.path.basename(fp)
                    ts = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
                    shutil.move(fp, os.path.join(self.archive_dir, f"{ts}_{base}"))
                else:
                    os.remove(fp)
            except Exception:
                # 出错时保留原文件用于排障
                continue
        return aggregated


# ==================== PLC通信模块 ====================

class PLCCommunication:
    """
    PLC通信模块
    负责通过 Modbus TCP 或 Modbus RTU 向PLC发送风机控制指令
    """
    
    def __init__(self, mode='tcp', host='192.168.1.100', port=502):
        """
        初始化PLC通信
        
        Args:
            mode: 'tcp' 或 'rtu'
            host: PLC IP地址（TCP模式）
            port: PLC端口（TCP模式，默认502）
        """
        self.mode = mode
        self.host = host
        self.port = port
        self.master = None
        self.is_connected = False
        
        # PLC寄存器映射（需根据实际PLC程序调整）
        self.register_map = {
            # 子风机频率设定寄存器（写）
            'sub_fan_1_freq': 100,
            'sub_fan_2_freq': 101,
            'sub_fan_3_freq': 102,
            'sub_fan_4_freq': 103,
            
            # 主风机频率设定寄存器（写）
            'main_fan_1_freq': 110,
            'main_fan_2_freq': 111,
            
            # 控制命令寄存器（写）
            'control_mode': 120,
            'emergency_stop': 121,
            
            # 风机状态反馈寄存器（读）
            'sub_fan_1_status': 200,
            'sub_fan_1_actual_freq': 201,
            'main_fan_1_status': 210,
            'main_fan_1_actual_freq': 211,
            
            # ⚠️ 已废弃：根据方案设计，压力传感器数据从传感器端读取，而非PLC
            # 风仓压力传感器（读） - 已废弃
            # 'pressure_sensor_1': 300,
            # 'pressure_sensor_2': 301,
        }
    
    def connect(self):
        """建立PLC连接"""
        if not MODBUS_AVAILABLE:
            print("✗ Modbus库未安装，无法连接PLC")
            return False
            
        try:
            if self.mode == 'tcp':
                self.master = modbus_tcp.TcpMaster(host=self.host, port=self.port)
                self.master.set_timeout(2.0)
                self.is_connected = True
                print(f"✓ PLC TCP连接成功: {self.host}:{self.port}")
            return True
        except Exception as e:
            print(f"✗ PLC连接失败: {str(e)}")
            self.is_connected = False
            return False
    
    def disconnect(self):
        """关闭PLC连接"""
        self.is_connected = False
        print("PLC连接已关闭")
    
    def write_fan_frequency(self, fan_type, fan_id, frequency):
        """
        向PLC写入风机频率设定
        
        Args:
            fan_type: 'main' 或 'sub'
            fan_id: 风机编号
            frequency: 频率值 (Hz)
            
        Returns:
            bool: 写入成功返回True
        """
        if not self.is_connected:
            print("✗ PLC未连接")
            return False
        
        try:
            if fan_type == 'sub':
                register_key = f'sub_fan_{fan_id}_freq'
            elif fan_type == 'main':
                register_key = f'main_fan_{fan_id}_freq'
            else:
                print(f"✗ 未知的风机类型: {fan_type}")
                return False
            
            register_addr = self.register_map.get(register_key)
            if register_addr is None:
                print(f"✗ 未找到寄存器映射: {register_key}")
                return False
            
            freq_value = int(frequency * 10)
            
            self.master.execute(
                1,
                cst.WRITE_SINGLE_REGISTER,
                register_addr,
                output_value=freq_value
            )
            
            print(f"✓ PLC写入成功: {fan_type}_fan_{fan_id} = {frequency}Hz")
            return True
            
        except Exception as e:
            print(f"✗ PLC写入失败: {str(e)}")
            return False
    
    def write_all_fans_frequency(self, control_result):
        """
        批量写入所有风机频率
        
        Args:
            control_result: 控制结果字典
        """
        success_count = 0
        
        sub_freq = control_result.get('sub_fan_freq', 20)
        for i in range(1, 5):
            if self.write_fan_frequency('sub', i, sub_freq):
                success_count += 1
        
        main_freq = control_result.get('main_fan_freq', 30)
        for i in range(1, 3):
            if self.write_fan_frequency('main', i, main_freq):
                success_count += 1
        
        return success_count == 6
    
    def read_pressure_sensors(self):
        """
        ⚠️ 已废弃：根据方案设计，压力传感器数据应从传感器端读取，而非PLC
        
        原设计：读取风仓压力传感器数据（从PLC）
        新设计：压力传感器通过RS485或其他接口直接连接到上位机
        
        Returns:
            tuple: (None, None) - 此方法已废弃
        """
        print("⚠️ 警告：read_pressure_sensors()方法已废弃，压力传感器应从传感器端读取")
        return None, None
        
        # 以下代码已废弃，保留仅供参考
        # if not self.is_connected:
        #     return None, None
        # 
        # try:
        #     addr = self.register_map['pressure_sensor_1']
        #     response = self.master.execute(1, cst.READ_HOLDING_REGISTERS, addr, 2)
        #     
        #     pressure1 = response[0] / 1000.0
        #     pressure2 = response[1] / 1000.0
        #     
        #     return pressure1, pressure2
        #     
        # except Exception as e:
        #     print(f"✗ 读取压力传感器失败: {str(e)}")
        #     return None, None
    
    def emergency_stop(self):
        """发送紧急停止指令"""
        try:
            addr = self.register_map['emergency_stop']
            self.master.execute(1, cst.WRITE_SINGLE_REGISTER, addr, output_value=1)
            print("⚠ 已发送紧急停止指令到PLC")
            return True
        except Exception as e:
            print(f"✗ 紧急停止指令发送失败: {str(e)}")
            return False


class MultiSensorData:
    """
    多传感器数据结构类
    用于存储和管理6个传感器的数据
    """

    def __init__(self):
        # 存储6个传感器的原始数据，键为传感器ID（Q11, Q12等）
        self.sensor_data = {}
        # 数据时间戳
        self.timestamp = None
        # 每个传感器的环境得分和详细信息
        self.individual_scores = {}
        # 所有传感器中的最低分
        self.min_score = 0.0
        # 控制决策所依据的最低分传感器ID
        self.controlling_sensor = None


class DataFileReader:
    """
    传感器数据文件读取器 - 多传感器版本
    增强功能：支持6传感器网络架构和智能权重调整
    """

    def __init__(self):
        # 当前多传感器数据
        self.current_multi_data = MultiSensorData()
        # 历史数据记录
        self.data_history = []
        # 模拟数据记录
        self.simulation_data = []
        # 当前权重模式
        self.current_weight_mode = "标准模式(AHP权重)"
        # 权重调整原因说明
        self.weight_change_reason = "初始标准模式"

    def read_csv_file(self, file_path):
        """
        读取CSV格式的传感器数据文件
        参数: file_path - 文件路径
        返回: (成功状态, 消息字符串)
        """
        try:
            # 读取CSV文件
            df = pd.read_csv(file_path)

            # 检查必要的列是否存在
            required_columns = ['timestamp', 'sensor_id', 'CO', 'O2', 'dust', 'wind', 'temp', 'mileage']
            missing_cols = [col for col in required_columns if col not in df.columns]
            if missing_cols:
                raise ValueError(f"缺少必要列: {missing_cols}")

            # 清空历史数据
            self.data_history = []

            # 按时间戳分组处理数据
            timestamps = df['timestamp'].unique()

            for timestamp in timestamps:
                # 获取该时间戳的所有传感器数据
                timestamp_data = df[df['timestamp'] == timestamp]
                multi_data = MultiSensorData()
                multi_data.timestamp = datetime.strptime(timestamp, "%Y-%m-%d %H:%M:%S")

                # 处理每个传感器的数据
                for _, row in timestamp_data.iterrows():
                    sensor_id = row['sensor_id']
                    data = {
                        'CO': float(row['CO']),
                        'O2': float(row['O2']),
                        'dust': float(row['dust']),
                        'wind': float(row['wind']),
                        'temp': float(row['temp']),
                        'mileage': str(row['mileage'])
                    }

                    # 数据验证
                    if not (0 <= data['CO'] <= 320 and 15 <= data['O2'] <= 25 and
                            0 <= data['dust'] <= 300 and 0 <= data['wind'] <= 10 and
                            15 <= data['temp'] <= 40):
                        print(f"警告: 传感器 {sensor_id} 数据超出常规范围: {data}")

                    # 存储传感器数据
                    multi_data.sensor_data[sensor_id] = data

                # 添加到历史记录
                self.data_history.append(multi_data)

            if self.data_history:
                # 设置当前数据为最新的数据
                self.current_multi_data = self.data_history[-1]

            return True, f"成功读取 {len(timestamps)} 个时间点的多传感器数据"

        except Exception as e:
            return False, f"读取文件失败: {str(e)}"

    def get_intelligent_weights(self, data):
        """
        智能权重调整 - 根据环境数据自动选择最优权重
        参数: data - 传感器数据字典
        返回: (权重列表, 模式名称, 调整原因)
        """
        # 遍历所有智能权重规则
        for rule_name, rule in INTELLIGENT_WEIGHT_RULES.items():
            # 检查条件是否满足
            if rule['condition'](data):
                # 返回对应的权重配置
                return rule['weights'], f"智能模式-{rule_name}", rule['reason']
        # 默认返回标准模式
        return INTELLIGENT_WEIGHT_RULES['default']['weights'], "标准模式", "环境正常"

    def add_simulation_record(self, record):
        """添加模拟数据记录"""
        self.simulation_data.append(record)


# ==================== 风机运行参数计算类 ====================
class FanRuntimeData:
    """风机实时运行数据"""
    def __init__(self, fan_id):
        self.fan_id = fan_id
        self.frequency = 0.0  # Hz - 运行频率
        self.speed = 0.0  # RPM - 转速
        self.pressure = 0.0  # Pa - 风压
        self.airflow = 0.0  # m³/min - 风量
        self.power = 0.0  # kW - 功率
        self.timestamp = datetime.now()
    
    @staticmethod
    def calculate_from_frequency(fan_config, frequency):
        """
        根据运行频率计算风机各项运行参数
        
        物理关系（相似定律）：
        - 转速: n = n_rated × (f / f_rated)
        - 风量: Q = Q_rated × (f / f_rated)
        - 风压: P = P_rated × (f / f_rated)²
        - 功率: P = P_rated × (f / f_rated)³
        """
        f_rated = fan_config['rated_frequency']
        freq_ratio = frequency / f_rated
        
        runtime_data = FanRuntimeData(fan_config.get('name', ''))
        runtime_data.frequency = frequency
        
        # 转速计算
        runtime_data.speed = fan_config['rated_speed'] * freq_ratio
        
        # 风量计算(与频率成正比)
        runtime_data.airflow = fan_config['rated_airflow'] * freq_ratio
        
        # 风压计算(与频率平方成正比)
        runtime_data.pressure = fan_config['rated_pressure'] * (freq_ratio ** 2)
        
        # 功率计算(与频率立方成正比)
        runtime_data.power = fan_config['rated_power'] * (freq_ratio ** 3)
        
        # 添加随机波动(模拟真实测量)
        runtime_data.speed *= random.uniform(0.98, 1.02)
        runtime_data.airflow *= random.uniform(0.95, 1.05)
        runtime_data.pressure *= random.uniform(0.95, 1.05)
        runtime_data.power *= random.uniform(0.98, 1.02)
        
        runtime_data.timestamp = datetime.now()
        
        return runtime_data


class VentilationControlSystem(QMainWindow):
    """
    主控制系统界面类
    实现多传感器通风控制系统的用户界面和逻辑
    """

    def __init__(self):
        super().__init__()
        # 设置窗口标题和大小
        self.setWindowTitle("钻爆法施工隧道智能通风控制系统")
        # 设置合理的窗口尺寸，支持调整
        self.setMinimumSize(1200, 800)
        self.resize(1400, 900)
        self.setGeometry(100, 100, 1400, 900)

        # 初始化数据读取器
        self.data_reader = DataFileReader()
        
        # 传感器通信模块
        self.sensor_comm = SensorCommunication(port='COM1', baudrate=9600)
        
        #  PLC通信模块
        self.plc_comm = PLCCommunication(mode='tcp', host='192.168.1.100', port=502)
        # 文件投递模式
        self.file_input_enabled = False
        self.file_ingestor = None
        self.file_input_path = ""
        self.file_input_archive = ""
        
        # 实时数据更新定时器（替代模拟定时器）
        self.realtime_timer = QTimer()
        self.realtime_timer.timeout.connect(self.update_realtime_data)
        
        # 系统运行状态
        self.system_running = False
        self.sensor_connected = False
        self.plc_connected = False
        
        # 当前权重配置（CO、温度、O2、粉尘、风速）
        self.current_weights = [0.484, 0.229, 0.147, 0.045, 0.095]
        # 权重模式
        self.weight_mode = "preset"
        # 手动权重锁定状态
        self.manual_weight_locked = False

        # 主风机基础频率（Hz）
        self.main_fan_base_freq = 30
        # 主风机当前频率（初始值设为基础频率）
        self.main_fan_current_freq = 30.0
        # 上一次频率（用于死区控制）
        self.last_sub_fan_freq = 0

        # 系统运行模式
        self.current_mode = 'environmental'  # environmental 或 energy_saving
        # 控制模式 (manual 或 auto)
        self.control_mode = 'auto'  # manual 或 auto
        # 权限级别
        self.permission_level = 'advanced'  # advanced, intermediate, basic

        # 压力传感器实时数据（从传感器端读取）
        self.pressure_sensor_1 = 0.0  # kPa
        self.pressure_sensor_2 = 0.0  # kPa
        
        # 压力联动控制的持续时间判断
        self.pressure_low_duration = 0  # 压力偏低持续时间（秒）
        self.pressure_critical_duration = 0  # 压力严重不足持续时间（秒）
        self.pressure_normal_duration = 0  # 压力正常持续时间（秒）
        self.current_pressure_tier = 1  # 当前主风机档位（1基础/2补偿/3紧急）
        self.last_pressure_check_time = datetime.now()
        
        # ========== 6台风机实时运行数据 ==========
        # 初始化所有风机的运行参数（转速、风压、风量、频率、功率）
        self.fans_runtime_data = {}
        for fan_id, fan_config in FAN_NETWORK.items():
            # 初始频率设为30Hz
            initial_freq = 30.0 if fan_id.startswith('M') else 25.0
            self.fans_runtime_data[fan_id] = FanRuntimeData.calculate_from_frequency(
                fan_config, initial_freq
            )

        # 系统启动时间（用于计算运行时长）
        self.system_start_time = datetime.now()
        
        #  自动保存相关变量
        self.auto_save_enabled = False
        self.auto_save_path = ""
        self.auto_save_timer = QTimer()
        self.auto_save_timer.timeout.connect(self.auto_save_data)
        self.last_auto_save_time = datetime.now()
        self.auto_save_count = 0
        
        # 加载系统配置（可选）
        self.load_system_config()

        # 初始化用户界面
        self.init_ui()
        # 应用样式
        self.apply_styles()

    def get_environment_level_from_Q(self, Q_value):
        """
        根据Q值确定环境等级（1-5级）
        
        参数:
            Q_value - 环境质量得分，范围[0, 1]
        返回: 环境等级 (1-5)
            1: 劣 (Q∈[0.00, 0.20])
            2: 中下 (Q∈[0.20, 0.40])
            3: 中等 (Q∈[0.40, 0.60])
            4: 良 (Q∈[0.60, 0.80])
            5: 优 (Q∈[0.80, 1.00])
        """
        if Q_value < 0.20:
            return 1  # 劣
        elif Q_value < 0.40:
            return 2  # 中下
        elif Q_value < 0.60:
            return 3  # 中等
        elif Q_value < 0.80:
            return 4  # 良
        else:
            return 5  # 优
    
    def calculate_fan_frequency(self, Q_value, mileage):
        """
        根据环境质量得分Q和掘进里程计算风机频率
        采用"环境等级查表+频率区间随机+3Hz死区缓冲"策略
        
        控制逻辑（严格按照技术方案）：
        1. 根据Q值确定环境等级（1-5级）
        2. 根据环境等级和里程段，查表获取对应的频率区间
        3. 在频率区间内随机取一个整数频率值
        4. 与当前频率比较，相差≥3Hz才调整，否则保持不变
        
        参数:
            Q_value - 环境质量得分 (0-1范围)
            mileage - 掘进里程（米或里程段字符串）
        返回: (计算频率, 环境等级, 里程段key)
        """
        # 确定里程段
        if isinstance(mileage, str):
            # 如果传入的是里程段字符串，直接使用
            if mileage in ENVIRONMENT_LEVEL_FREQUENCY_MAP:
                mileage_key = mileage
            else:
                # 如果是数字字符串，转换后判断
                try:
                    mileage_num = float(mileage.replace('m', ''))
                    if mileage_num < 300:
                        mileage_key = '0-300m'
                    elif mileage_num < 800:
                        mileage_key = '300-800m'
                    elif mileage_num < 1300:
                        mileage_key = '800-1300m'
                    elif mileage_num < 1800:
                        mileage_key = '1300-1800m'
                    else:
                        mileage_key = '1800-2100m'
                except:
                    mileage_key = '0-300m'  # 默认
        else:
            # 数值类型，按范围判断
            try:
                mileage_num = float(mileage)
            except (ValueError, TypeError):
                mileage_num = 0
            
            if mileage_num < 300:
                mileage_key = '0-300m'
            elif mileage_num < 800:
                mileage_key = '300-800m'
            elif mileage_num < 1300:
                mileage_key = '800-1300m'
            elif mileage_num < 1800:
                mileage_key = '1300-1800m'
            else:
                mileage_key = '1800-2100m'
        
        # 根据Q值确定环境等级
        env_level = self.get_environment_level_from_Q(Q_value)
        
        # 查表获取频率区间
        if mileage_key in ENVIRONMENT_LEVEL_FREQUENCY_MAP:
            level_config = ENVIRONMENT_LEVEL_FREQUENCY_MAP[mileage_key]['levels'][env_level]
            freq_min, freq_max = level_config['freq_range']
        else:
            # 降级处理：使用默认值
            freq_min, freq_max = (20, 20)
        
        # 在频率区间内随机生成整数频率
        if freq_max > freq_min:
            target_freq = random.randint(freq_min, freq_max)
        else:
            target_freq = freq_min  # 单值频率直接使用
        
        return target_freq, env_level, mileage_key

    def calculate_fan_power(self, main_freq, sub_freq):
        """
        计算风机总功耗
        参数:
            main_freq - 主风机频率 (Hz)
            sub_freq - 子风机频率 (Hz)
        返回: 总功耗 (kW)
        """
        # 主风机功耗：P = P0 * (f/f0)^3
        main_power = FAN_POWER_CONFIG['rated_power'] * (main_freq / FAN_POWER_CONFIG['rated_frequency']) ** 3
        main_power = max(FAN_POWER_CONFIG['standby_power'], min(main_power, FAN_POWER_CONFIG['rated_power']))

        # 子风机功耗
        sub_power = FAN_POWER_CONFIG['sub_fan_rated_power'] * (sub_freq / FAN_POWER_CONFIG['rated_frequency']) ** 3
        sub_power = max(0, min(sub_power, FAN_POWER_CONFIG['sub_fan_rated_power']))

        total_power = main_power + sub_power
        return total_power, main_power, sub_power

    def apply_frequency_dead_zone(self, new_freq):
        """
        应用频率变化死区控制
        
        3Hz调控缓冲机制：
        - 将生成的输出频率与当前频率进行比较
        - 如果相差小于3Hz就维持现频率不变
        - 只有当差值≥3Hz时才执行频率调整
        
        参数:
            new_freq - 新计算出的频率（从频率区间内随机生成的整数）
        返回: 实际应用的频率
        """
        if abs(new_freq - self.last_sub_fan_freq) <= FAN_POWER_CONFIG['dead_zone']:
            # 变化幅度小于3Hz死区，保持上一频率
            return self.last_sub_fan_freq
        else:
            # 变化幅度超过3Hz死区，应用新频率
            self.last_sub_fan_freq = new_freq
            return new_freq

    def check_pressure_interlock(self, base_freq):
        """
        检查压力联动条件 - 主风机三档阶梯式调控（完整版，含持续时间判断）
        参数:
            base_freq - 基础频率（fbase，如30Hz）
        返回: (调整后的主风机频率, 是否调整, 调整说明)
        
        三档阶梯式调控：
        第一档（基础运行档）：基础频率fbase
        第二档（补偿运行档）：1.25×fbase（需压力偏低持续30秒）
        第三档（紧急升档）：1.5×fbase（压力严重不足，立即响应）
        
        降档逻辑：压力恢复并持续稳定60秒后，直接降回基础档
        """
        # 计算平均压力
        avg_pressure = (self.pressure_sensor_1 + self.pressure_sensor_2) / 2

        # 计算时间间隔（用于累计持续时间）
        current_time = datetime.now()
        if hasattr(self, 'last_pressure_check_time'):
            time_delta = (current_time - self.last_pressure_check_time).total_seconds()
        else:
            time_delta = 0
        self.last_pressure_check_time = current_time
        
        # 定义阈值
        PBASE = PRESSURE_SENSOR_CONFIG['normal_pressure_min']  # 0.15 MPa - 正常压力基准
        PALERT = PRESSURE_SENSOR_CONFIG['emergency_pressure_min']  # 0.10 MPa - 告警阈值
        
        # 判断压力状态并累计持续时间
        if avg_pressure < PALERT:
            # 压力严重不足（<0.10 MPa）
            self.pressure_critical_duration += time_delta
            self.pressure_low_duration = 0
            self.pressure_normal_duration = 0
        elif avg_pressure < PBASE:
            # 压力偏低（0.10~0.15 MPa）
            self.pressure_low_duration += time_delta
            self.pressure_critical_duration = 0
            self.pressure_normal_duration = 0
        else:
            # 压力正常（≥0.15 MPa）
            self.pressure_normal_duration += time_delta
            self.pressure_low_duration = 0
            self.pressure_critical_duration = 0
        
        # 升档逻辑
        # 第三档（紧急升档）：压力<Palert，立即无延迟升档
        if avg_pressure < PALERT:
            self.current_pressure_tier = 3
            adjusted_freq = base_freq * 1.5
            return min(adjusted_freq, 50.0), True, "第三档：压力严重不足(<0.10MPa)，主风机立即紧急升档至1.5×fbase"
        
        # 第二档（补偿运行档）：压力在Palert~Pbase之间，持续30秒后升档
        elif avg_pressure < PBASE and self.pressure_low_duration >= 30:
            if self.current_pressure_tier < 2:  # 只有从第一档才升到第二档
                self.current_pressure_tier = 2
            adjusted_freq = base_freq * 1.25
            return min(adjusted_freq, 50.0), True, f"第二档：压力偏低(0.10~0.15MPa)持续{self.pressure_low_duration:.0f}秒，主风机补偿运行至1.25×fbase"
        
        # 降档逻辑：压力恢复正常并持续稳定60秒，直接降回第一档
        if avg_pressure >= PBASE and self.pressure_normal_duration >= 60:
            if self.current_pressure_tier > 1:
                self.current_pressure_tier = 1
                self.pressure_normal_duration = 0  # 重置计数器
                return base_freq, True, f"降档至第一档：压力恢复正常(≥0.15MPa)并稳定{self.pressure_normal_duration:.0f}秒，主风机降回基础运行"
        
        # 维持当前档位
        if self.current_pressure_tier == 3:
            adjusted_freq = base_freq * 1.5
            return min(adjusted_freq, 50.0), True, "第三档：维持紧急运行状态"
        elif self.current_pressure_tier == 2:
            adjusted_freq = base_freq * 1.25
            return min(adjusted_freq, 50.0), True, "第二档：维持补偿运行状态"
        else:
            # 第一档（基础运行档）
            return base_freq, False, "第一档：压力正常，主风机基础运行"

    def calculate_environment_assessment(self, data, weights=None):
        """
        执行单个传感器的环境评估计算
        
        参数:
            data - 传感器数据字典
            weights - 权重列表，如果为None则使用当前权重
        
        返回: (环境质量得分Q, 环境等级, 等级描述, 标准化得分列表)
            - Q: 环境质量得分，范围[0, 1]
            - 环境等级: 1-5（1=劣, 2=中下, 3=中等, 4=良, 5=优）
            - 等级描述: 环境质量描述字符串
            - S: 标准化得分列表[S1, S2, S3, S4, S5]
        """
        # 使用当前权重如果未提供
        if weights is None:
            weights = self.current_weights

        # 标准化公式（顺序：CO、温度、O2、粉尘、风速）
        S1 = (320 - data['CO']) / 320  # CO标准化得分（范围0-320ppm）
        S2 = (30 - min(data['temp'], 30)) / 10  # 温度标准化得分
        S3 = (min(data['O2'], 22) - 20) / 2 if data['O2'] >= 20 else 0  # O2标准化得分
        S4 = (200 - min(data['dust'], 200)) / 200  # 粉尘标准化得分
        S5 = min(data['wind'], 3) / 3  # 风速标准化得分（上限改为3m/s）

        # 组合所有得分（按AHP权重顺序：CO、温度、O2、粉尘、风速）
        S = [S1, S2, S3, S4, S5]
        # 计算加权总分
        Q = sum(w * s for w, s in zip(weights, S))
        # 确保得分在0-1范围内
        Q = max(0, min(Q, 1))

        # 双重一票否决机制
        # 重要：一票否决只影响环境等级，将Q值强制设为最低分
        # CO≥15ppm 或 O2<20% -> 强制环境等级1（劣），触发最高频率通风
        veto_triggered = False
        if data['CO'] >= 15 or data['O2'] < 20.0:
            env_level = 1  # 劣
            level_desc = "劣（触发一票否决）"
            veto_triggered = True
            # 一票否决时，Q值保持不变，但环境等级强制为1
            return Q, env_level, level_desc, S

        # 根据Q值确定环境等级（1-5级）
        # 注意：这里使用的阈值与ENVIRONMENT_LEVEL_FREQUENCY_MAP中的Q_range保持一致
        env_level = self.get_environment_level_from_Q(Q)
        
        # 环境等级描述
        level_desc_map = {
            1: "劣",
            2: "中下",
            3: "中等",
            4: "良",
            5: "优"
        }
        level_desc = level_desc_map.get(env_level, "未知")

        return Q, env_level, level_desc, S

    def calculate_multi_sensor_assessment(self, multi_data, weights=None):
        """
        计算多传感器环境评估
        参数:
            multi_data - MultiSensorData对象
            weights - 权重列表
        返回: 更新了individual_scores的MultiSensorData对象
        """
        if weights is None:
            weights = self.current_weights

        # 为每个传感器计算得分
        for sensor_id, data in multi_data.sensor_data.items():
            Q, env_level, level_desc, S = self.calculate_environment_assessment(data, weights)
            # 检查数据是否超标
            exceeds = self.check_sensor_exceeds_standard(data, sensor_id)
            
            # 存储每个传感器的得分信息
            multi_data.individual_scores[sensor_id] = {
                'Q': Q,
                'env_level': env_level,
                'level': level_desc,
                'S': S,
                'exceeds': exceeds,
                'weight_mode': self.data_reader.current_weight_mode,
                'weight_reason': self.data_reader.weight_change_reason
            }

        return multi_data

    def find_min_score_sensor(self, individual_scores):
        """
        找到最低分传感器
        参数: individual_scores - 各传感器得分字典
        返回: (最低分, 控制传感器ID)
        """
        min_score = 1.0
        controlling_sensor = None

        # 遍历所有传感器得分，找到最低分
        for sensor_id, score_data in individual_scores.items():
            if score_data['Q'] < min_score:
                min_score = score_data['Q']
                controlling_sensor = sensor_id

        return min_score, controlling_sensor

    def check_emergency_upgrade(self, individual_scores, current_env_level):
        """
        检查是否需要紧急升级环境等级（5级体系）
        风机处于基础档正常运行时的升级控制规则：
        - CO超限 → 环境1级（劣）
        - 粉尘超限 → 环境2级（中下）
        - 温度超限 → 环境3级（中等）
        - O2不达标 → 环境3级（中等）
        
        参数:
            individual_scores - 各传感器得分字典
            current_env_level - 当前环境等级
        返回: 紧急升级后的环境等级
        """
        emergency_level = current_env_level

        # 双重一票否决机制已在calculate_environment_assessment中处理
        # 这里保留其他紧急检查逻辑（风机处于基础档正常运行时）
        for sensor_id, score_data in individual_scores.items():
            exceeds = score_data['exceeds']
            data = self.get_sensor_data_by_id(sensor_id)
            
            if not data:
                continue

            # CO超限 -> 环境1级（劣）- 已在评估函数中通过一票否决处理
            if any('CO超标' in exceed for exceed in exceeds) or data.get('CO', 0) >= 15:
                emergency_level = min(emergency_level, 1)

            # 粉尘超限 -> 环境2级（中下）
            elif any('粉尘超标' in exceed for exceed in exceeds) or data.get('dust', 0) > 2:
                emergency_level = min(emergency_level, 2)

            # 温度超限 -> 环境3级（中等）
            elif any('温度超标' in exceed for exceed in exceeds) or data.get('temp', 0) > 25:
                emergency_level = min(emergency_level, 3)

            # O2不达标 -> 环境3级（中等）
            elif any('O2偏低' in exceed for exceed in exceeds) or data.get('O2', 20) < 20:
                emergency_level = min(emergency_level, 3)

        return emergency_level

    def get_fan_control_by_min_score(self, multi_data):
        """
        基于最低Q值的风机频率控制决策（按照技术方案11月版）
        
        控制流程：
        1. 计算所有传感器的环境质量得分Q
        2. 取最低Q值（代表最差环境条件）
        3. 根据最低Q值和里程段，查表获取对应的频率区间
        4. 在频率区间内随机取一个整数频率
        5. 应用3Hz死区缓冲机制
        6. 主风机根据压力传感器进行三级阶梯控制
        
        参数: 
            multi_data - MultiSensorData对象
        返回: 
            控制决策字典
        """
        # 计算所有传感器得分
        multi_data = self.calculate_multi_sensor_assessment(multi_data)

        # 找到最低Q值（最差环境）
        min_score, controlling_sensor = self.find_min_score_sensor(multi_data.individual_scores)
        multi_data.min_score = min_score
        multi_data.controlling_sensor = controlling_sensor

        # 获取控制传感器的环境等级
        controlling_sensor_data = multi_data.individual_scores[controlling_sensor]
        env_level = controlling_sensor_data.get('env_level', 1)  # 环境等级（1-5级）
        
        # ✅ 获取掘进里程段（从界面选择，而不是传感器数据）
        # 这样用户可以在系统运行前设置好里程段，系统运行中里程段会被锁定
        mileage_key = self.get_current_mileage_key()

        # 核心控制逻辑：直接用最低Q值和里程段计算频率
        # 这里不再使用"档位"概念，直接基于Q值查表
        calculated_sub_freq, calculated_env_level, mileage_key = self.calculate_fan_frequency(min_score, mileage_key)
        
        # 更新环境等级（使用计算出的值）
        env_level = calculated_env_level
        
        # 应用频率死区控制（3Hz缓冲）
        sub_fan_freq = self.apply_frequency_dead_zone(calculated_sub_freq)

        # 检测死区是否阻止了频率变化
        freq_changed = abs(sub_fan_freq - calculated_sub_freq) > 0.1

        # 模拟压力传感器变化（真实反映风机、里程、环境的综合影响）
        if multi_data and multi_data.sensor_data:
            first_sensor = list(multi_data.sensor_data.values())[0]
            
            # 1. 基础压力（与主风机频率正相关，使用当前主风机频率）
            current_main_freq = getattr(self, 'main_fan_current_freq', 30)  # 使用当前频率，默认30Hz
            base_pressure = 0.08 + (current_main_freq / 50.0) * 0.12  # 主风机频率越高，基础压力越高
            
            # 2. 里程影响（通风距离越长，压力损失越大）
            # ✅ 使用界面选择的里程段
            mileage_key = self.get_current_mileage_key()
            mileage_factor = {
                '0-300m': 1.0,      # 短距离，压力损失小
                '300-800m': 0.85,   # 压力损失15%
                '800-1300m': 0.70,  # 压力损失30%
                '1300-1800m': 0.60, # 压力损失40%
                '1800-2100m': 0.50  # 压力损失50%
            }.get(mileage_key, 1.0)
            
            # 3. 环境恶化影响（CO浓度高时，需要更大通风量，压力会降低）
            if 'CO' in first_sensor:
                co_norm = min(first_sensor['CO'] / 100, 1.0)  # 归一化CO浓度
                env_factor = 1.0 - co_norm * 0.25  # 环境恶劣时压力降低最多25%
            else:
                env_factor = 1.0
            
            # 4. 风管漏风模拟（随机波动模拟漏风和风管状态）
            leak_factor = random.uniform(0.90, 1.0)  # 漏风导致压力损失0-10%
            
            # 综合计算最终压力
            final_pressure = base_pressure * mileage_factor * env_factor * leak_factor
            
            # 5. 两个传感器值略有差异（模拟真实测量）
            self.pressure_sensor_1 = max(0.05, min(0.25, final_pressure + random.uniform(-0.01, 0.01)))
            self.pressure_sensor_2 = max(0.05, min(0.25, final_pressure + random.uniform(-0.01, 0.01)))

        # 更新压力显示
        if hasattr(self, 'pressure_info_label'):
            avg_pressure = (self.pressure_sensor_1 + self.pressure_sensor_2) / 2
            
            # 更新平均压力
            if hasattr(self, 'pressure_avg_label'):
                self.pressure_avg_label.setText(
                    f"<div style='text-align: center;'><b style='font-size: 13px; color: #000000;'>平均值：{avg_pressure:.3f} MPa</b></div>"
                )
            
            # 更新详细传感器数据
            self.pressure_info_label.setText(
                f"<div style='padding: 8px; line-height: 2.0;'>"
                f"<div style='margin-bottom: 6px;'>"
                f"<span style='font-size: 13px; color: #333;'>传感器1：</span>"
                f"<span style='font-size: 14px; font-weight: bold; color: #000;'>{self.pressure_sensor_1:.3f} MPa</span>"
                f"</div>"
                f"<div>"
                f"<span style='font-size: 13px; color: #333;'>传感器2：</span>"
                f"<span style='font-size: 14px; font-weight: bold; color: #000;'>{self.pressure_sensor_2:.3f} MPa</span>"
                f"</div>"
                f"</div>"
            )
            
            # 更新压力状态指示
            if hasattr(self, 'pressure_status_label'):
                pressure_status = "正常" if avg_pressure >= 0.15 else ("偏低" if avg_pressure >= 0.10 else "严重不足")
                self.pressure_status_label.setText(
                    f"<div style='text-align: center; font-size: 13px; font-weight: bold; color: #000000; padding: 6px;'>状态：{pressure_status}</div>"
                )
            
            # 更新主风机档位和持续时间显示
            if hasattr(self, 'pressure_tier_label'):
                tier_names = {1: "第1档（基础运行）", 2: "第2档（补偿运行）", 3: "第3档（紧急升档）"}
                tier_name = tier_names.get(self.current_pressure_tier, "未知")
                
                # 根据当前状态显示相应的持续时间
                if avg_pressure >= 0.15:
                    duration_text = f"正常压力持续：{self.pressure_normal_duration:.0f}秒（60秒后可降档）"
                elif avg_pressure >= 0.10:
                    duration_text = f"压力偏低持续：{self.pressure_low_duration:.0f}秒（30秒后升至第2档）"
                else:
                    duration_text = f"压力严重不足持续：{self.pressure_critical_duration:.0f}秒（立即升至第3档）"
                
                self.pressure_tier_label.setText(
                    f"<div style='padding: 8px; line-height: 1.8;'>"
                    f"<div style='text-align: center; margin-bottom: 6px;'>"
                    f"<span style='font-size: 13px; color: #333;'>主风机档位：</span>"
                    f"<span style='font-size: 13px; font-weight: bold; color: #000;'>{tier_name}</span>"
                    f"</div>"
                    f"<div style='text-align: center; font-size: 12px; color: #666;'>"
                    f"{duration_text}"
                    f"</div>"
                    f"</div>"
            )

        # 主风机压力联动
        main_fan_freq, pressure_adjusted, pressure_msg = self.check_pressure_interlock(self.main_fan_base_freq)
        self.main_fan_current_freq = main_fan_freq

        # 返回控制决策结果
        return {
            'env_level': env_level,  # 环境等级（1-5级：1劣→5优）
            'sub_fan_freq': sub_fan_freq,  # 实际应用的子风机频率（经过死区处理）
            'calculated_sub_freq': calculated_sub_freq,  # 计算出的目标频率
            'main_fan_freq': main_fan_freq,  # 主风机频率
            'min_score': min_score,  # 最低Q值
            'controlling_sensor': controlling_sensor,  # 控制传感器ID
            'individual_scores': multi_data.individual_scores,  # 各传感器得分
            'mileage': mileage_key,  # 里程段（兼容性）
            'mileage_key': mileage_key,  # 里程段键值
            'freq_dead_zone_applied': not freq_changed,  # 是否被死区阻止
            'pressure_adjusted': pressure_adjusted,  # 压力是否调整
            'pressure_message': pressure_msg  # 压力调整信息
        }

    def check_can_drop_to_base(self, individual_scores):
        """
        检查是否可以降至基础档运行
        参数: individual_scores - 各传感器得分字典
        返回: 布尔值，True表示可以降至基础档
        """
        for sensor_id, score_data in individual_scores.items():
            # 如果有任何超标，不能降至基础档
            if score_data['exceeds']:
                return False

            data = self.get_sensor_data_by_id(sensor_id)
            if data:
                # 检查具体指标是否达标
                if (data['CO'] > 15 or data['dust'] > 2 or data['temp'] > 25 or
                        data['O2'] < 20):
                    return False

                # 检查风速要求
                if 'Q11' in sensor_id or 'Q12' in sensor_id:
                    if data['wind'] < 0.5:  # 掌子面风速要求
                        return False
                else:
                    if data['wind'] < 0.3:  # 其他位置风速要求
                        return False

        return True

    def get_sensor_data_by_id(self, sensor_id):
        """
        根据传感器ID获取数据
        """
        if hasattr(self, 'data_reader') and self.data_reader.current_multi_data:
            return self.data_reader.current_multi_data.sensor_data.get(sensor_id)
        return None

    def check_sensor_exceeds_standard(self, data, sensor_id):
        """
        检查单个传感器数据是否超标（支持双阈值模式）
        参数:
            data - 传感器数据
            sensor_id - 传感器ID
        返回: 超标信息列表
        """
        exceeds = []
        # 根据当前运行模式选择阈值标准
        mode_thresholds = MODE_THRESHOLDS.get(self.current_mode, MODE_THRESHOLDS['environmental'])
        
        # 基础环境标准作为备用
        standards = ENVIRONMENT_STANDARDS.copy()

        # 应用位置特定的风速标准
        wind_min = mode_thresholds.get('wind_min', standards['wind']['min'])
        if sensor_id in LOCATION_STANDARDS:
            wind_min = max(wind_min, LOCATION_STANDARDS[sensor_id]['wind_min'])

        # 检查CO浓度是否超标
        co_max = mode_thresholds['CO']['max']
        if data['CO'] > co_max:
            exceeds.append(f"CO超标: {data['CO']:.1f} > {co_max} ppm")

        # 检查O2浓度是否偏低
        o2_min = mode_thresholds['O2']['min']
        if data['O2'] < o2_min:
            exceeds.append(f"O2偏低: {data['O2']:.1f} < {o2_min}%")
        elif data['O2'] > 22:
            exceeds.append(f"O2偏高: {data['O2']:.1f} > 22%")

        # 检查粉尘浓度是否超标
        dust_max = mode_thresholds['dust']['max']
        if data['dust'] > dust_max:
            exceeds.append(f"粉尘超标: {data['dust']:.1f} > {dust_max} mg/m³")

        # 检查风速是否偏低
        if data['wind'] < wind_min:
            exceeds.append(f"风速偏低: {data['wind']:.2f} < {wind_min} m/s")

        # 检查温度是否超标
        temp_max = mode_thresholds['temp']['max']
        if data['temp'] > temp_max:
            exceeds.append(f"温度超标: {data['temp']:.1f} > {temp_max}℃")

        return exceeds

    # ==================== 模拟方法已删除 ====================
    # 以下模拟方法已从实际运行系统中删除：
    # - read_sensor_data(sensor_id, base_params) - 模拟传感器读取
    # - generate_sensor_raw_data() - 模拟数据生成
    # - simulate_real_time_data() - 模拟实时更新
    #
    # 实际系统使用：
    # - SensorCommunication.read_sensor_data() - 真实传感器读取
    # - update_realtime_data() - 实时数据更新与PLC控制
    # ====================================================

    # ==================== ✅ 实时数据更新方法（替代模拟方法） ====================
    
    def update_realtime_data(self):
        """
        ========== 实时数据更新（从传感器读取→环境判断→控制决策→PLC输出） ==========
        
        流程说明:
        1. [数据采集层] 从RS485传感器读取原始数据
        2. [数据处理层] 读取并整理各传感器数据
        3. [判断分析层] 使用AHP权重算法分析环境质量
        4. [控制决策层] 根据分析结果决定风机运行参数
        5. [执行输出层] 通过PLC控制风机变频器
        6. [监测反馈层] 显示运行状态并记录历史数据
        """
        if not self.system_running:
            return
        
        try:
            # ========== 步骤1: 读取数据（优先文件投递，其次串口） ==========
            sensor_data = {}
            if getattr(self, 'file_input_enabled', False) and self.file_ingestor:
                file_batch = self.file_ingestor.read_latest_batch()
                if file_batch:
                    # 将文件批量数据转换为系统统一格式
                    for sid, rec in file_batch.items():
                        sensor_data[sid] = {
                            'sensor_id': sid,
                            'location': SENSOR_NETWORK.get(sid, {}).get('location', ''),
                            'timestamp': datetime.now(),
                            'CO': float(rec.get('CO', 0)),
                            'O2': float(rec.get('O2', 20)),
                            '温度': float(rec.get('temp', 25)),
                            '风速': float(rec.get('wind', 0.5)),
                            '粉尘': float(rec.get('dust', 0)),
                            'status': 'normal'
                        }
            # 若文件无数据则回退到串口
            if not sensor_data:
                sensor_data = self.sensor_comm.read_all_sensors()
            
            if not sensor_data:
                self.data_info_label.setText("⚠ 传感器数据读取失败")
                self.data_info_label.setStyleSheet("color: red;")
                return
            
            # ========== 步骤2: 检查数据有效性 ==========
            valid_sensors = [s for s in sensor_data.values() if s.get('status') == 'normal']
            if len(valid_sensors) < 3:  # 至少需要3个传感器正常
                self.data_info_label.setText(f"⚠ 传感器故障过多 ({len(valid_sensors)}/6)")
                self.data_info_label.setStyleSheet("color: red;")
                return
            
            # ========== 步骤3: 构造 MultiSensorData 对象 ==========
            multi_data = MultiSensorData()
            multi_data.timestamp = datetime.now()
            
            for sensor_id, data in sensor_data.items():
                if data.get('status') == 'normal':
                    multi_data.sensor_data[sensor_id] = {
                        'CO': data['CO'],
                        'O2': data['O2'],
                        'temp': data['温度'],
                        'wind': data['风速'],
                        'dust': data['粉尘'],
                    }
            
            # ========== 步骤4: 读取压力传感器（从传感器端） ==========
            # TODO: 实际部署时需要通过传感器通信接口读取压力数据
            # 压力传感器应该通过RS485或其他接口直接连接到上位机
            # 暂时使用模拟数据，实际部署时需要实现具体的压力传感器读取逻辑
            # 例如：p1, p2 = self.read_pressure_sensors_from_device()
            pass
            
            # ========== 步骤5: 执行控制算法（保持原有逻辑） ==========
            control_result = self.get_fan_control_by_min_score(multi_data)
            
            # 应用频率死区
            control_result['sub_fan_freq'] = self.apply_frequency_dead_zone(
                control_result['sub_fan_freq']
            )
            
            # 检查压力联动
            control_result['main_fan_freq'] = self.check_pressure_interlock(
                control_result['main_fan_freq']
            )

            # 计算功耗
            total_power, main_power, sub_power = self.calculate_fan_power(
                control_result['main_fan_freq'],
                control_result['sub_fan_freq']
            )
            control_result['total_power'] = total_power
            control_result['main_power'] = main_power
            control_result['sub_power'] = sub_power

            # ========== 步骤6: 发送控制指令到PLC ==========
            if self.control_mode == 'auto' and self.plc_connected:
                success = self.plc_comm.write_all_fans_frequency(control_result)
                if not success:
                    self.data_info_label.setText("⚠ PLC控制指令发送失败")
                    self.data_info_label.setStyleSheet("color: orange;")
                    # 继续运行，不返回
            
            # ========== 步骤7: 更新UI显示 ==========
            self.update_multi_sensor_display(multi_data, control_result)
            self.update_control_decision_display(control_result)
            self.update_fans_display()
            
            # ========== 步骤8: 环境质量诊断 ==========
            diagnosis = self.diagnose_environment_quality(control_result, multi_data)
            self.update_simulation_status_display(diagnosis)
            
            # ========== 步骤9: 保存历史数据 ==========
            record = multi_data
            record.individual_scores = control_result['individual_scores']
            record.min_score = control_result['min_score']
            record.controlling_sensor = control_result['controlling_sensor']
            record.total_power = control_result.get('total_power', 0)
            record.main_power = control_result.get('main_power', 0)
            record.sub_power = control_result.get('sub_power', 0)
            
            # 保存频率信息
            record.extra_data = {
                'main_fan_freq': control_result.get('main_fan_freq', self.main_fan_current_freq),
                'sub_fan_freq': control_result['sub_fan_freq'],
                'env_level': control_result.get('env_level', 1),
                'pressure_sensor_1': self.pressure_sensor_1,
                'pressure_sensor_2': self.pressure_sensor_2,
                'pressure_tier': self.current_pressure_tier
            }

            # 添加到历史记录
            self.data_reader.data_history.append(record)

            # 限制历史数据长度
            if len(self.data_reader.data_history) > 1000:
                self.data_reader.data_history.pop(0)
            
            # ========== 步骤10: 更新图表 ==========
            if hasattr(self, 'data_viz_widget'):
                self.data_viz_widget.update_chart(self.data_reader.data_history)
                self.data_viz_widget.update_power_chart(self.data_reader.data_history)

            # 更新状态栏
            self.data_info_label.setText(
                f"✓ 系统正常运行 | 有效传感器: {len(valid_sensors)}/6 | "
                f"风机频率: 子{control_result['sub_fan_freq']:.0f}Hz / "
                f"主{control_result['main_fan_freq']:.0f}Hz"
            )
            self.data_info_label.setStyleSheet("color: green;")

        except Exception as e:
            error_msg = f"✗ 实时更新错误: {str(e)}"
            print(error_msg)
            self.data_info_label.setText(error_msg)
            self.data_info_label.setStyleSheet("color: red;")
            
            import traceback
            traceback.print_exc()

    def diagnose_environment_quality(self, control_result, multi_data):
        """
        ========== 第三步:环境质量诊断 ==========
        根据传感器数据和控制结果,诊断当前环境质量状况
        
        这一步体现了"读取检测数据→判断环境状况"的过程
        不是预设环境好坏,而是通过AHP算法计算出的综合得分来判断
        """
        min_score = control_result['min_score']
        env_level = control_result['env_level']
        controlling_sensor = control_result['controlling_sensor']
        
        # 环境质量等级判断(基于5级分级标准)
        if min_score >= 0.9:
            quality_level = "优"
            description = "环境质量优秀，各项指标完全达标"
        elif min_score >= 0.7:
            quality_level = "良"
            description = "环境质量较好，污染物浓度较低"
        elif min_score >= 0.5:
            quality_level = "中等"
            description = "环境质量中等，各指标无明显安全风险"
        elif min_score >= 0.3:
            quality_level = "中下"
            description = "环境质量较差，污染物浓度偏高"
        else:
            quality_level = "劣"
            description = "环境质量恶劣，存在严重安全隐患"
        
        # 获取控制传感器数据用于详细诊断
        sensor_data = multi_data.sensor_data.get(controlling_sensor, {})
        
        # 构建诊断报告
        diagnosis = {
            'quality_level': quality_level,
            'description': description,
            'min_score': min_score,
            'env_level': env_level,
            'controlling_sensor': controlling_sensor,
            'sensor_data': sensor_data,
            'timestamp': multi_data.timestamp
        }
        
        return diagnosis

    def update_simulation_status_display(self, diagnosis):
        """
        更新环境诊断状态显示
        体现"数据采集→环境判断→风机控制→效果监测"的完整流程
        """
        # 计算已运行时间
        start_time = getattr(self, 'system_start_time', datetime.now())
        elapsed_seconds = (datetime.now() - start_time).seconds
        minutes = elapsed_seconds // 60
        seconds = elapsed_seconds % 60
        
        # 构建状态显示
        status_html = f"""
        <div style='text-align:center;padding:10px;background:#f8f9fa;border-radius:5px;border:2px solid #cccccc;'>
            <div style='font-size:14px;font-weight:bold;color:#000000;margin-bottom:6px;'>
                环境质量: {diagnosis['quality_level']}
            </div>
            <div style='font-size:12px;color:#000000;margin-bottom:6px;'>
                {diagnosis['description']}
            </div>
            <div style='font-size:11px;color:#000000;margin-bottom:6px;'>
                <span>数据采集</span> → 
                <span>环境判断</span> → 
                <span>风机控制</span> → 
                <span>效果监测</span>
            </div>
            <div style='font-size:12px;color:#000000;margin-top:5px;'>
                <b>运行时间:</b> {minutes:02d}:{seconds:02d} | 
                <b>综合得分:</b> {diagnosis['min_score']:.3f} | 
                <b>环境等级:</b> 第{diagnosis['env_level']}级
            </div>
        </div>
        """

        if hasattr(self, 'simulation_status_label'):
            self.simulation_status_label.setText(status_html)

    def update_multi_sensor_display(self, multi_data, control_result):
        """
        更新多传感器数据显示
        参数:
            multi_data - MultiSensorData对象
            control_result - 控制决策结果
        """
        # 使用网格布局来排列6个传感器板块
        if not hasattr(self, 'sensor_grid_layout'):
            return

        # 如果传感器板块不存在，则创建它们
        if not hasattr(self, 'sensor_groups'):
            self.sensor_groups = {}
            self.sensor_labels = {}
            self.create_sensor_groups()

        # 更新每个传感器的数据
        for sensor_id in sorted(multi_data.sensor_data.keys()):
            data = multi_data.sensor_data[sensor_id]
            score_info = control_result['individual_scores'][sensor_id]

            # 标记最低分传感器
            is_controlling = sensor_id == control_result['controlling_sensor']
            sensor_group = self.sensor_groups[sensor_id]

            if is_controlling:
                sensor_group.setStyleSheet("QGroupBox { border: 2px solid red; }")
            else:
                sensor_group.setStyleSheet("QGroupBox { border: 2px solid #cccccc; }")

            # 更新环境得分显示
            score_label = self.sensor_labels[sensor_id]['score']
            score_label.setText(f"环境得分: {score_info['Q']:.3f} ({score_info['level']})")
            if is_controlling:
                score_label.setStyleSheet("color: red;")
            else:
                score_label.setStyleSheet("color: black;")

            # 更新详细数据显示 - 技术方案单位要求
            data_text = f"""
CO: {data['CO']:.1f} mg/m3
温度: {data['temp']:.1f} ℃
O₂: {data['O2']:.1f} %
风速: {data['wind']:.2f} m/s
粉尘: {data['dust']:.1f} mg/m3
里程: {data['mileage']}
            """.strip()
            self.sensor_labels[sensor_id]['data'].setText(data_text)

            # 更新标准化得分显示 - 顺序：CO、温度、O2、粉尘、风速（使用HTML格式）
            S = score_info['S']
            standardized_html = f"""
            <div style='font-size: 12px; line-height: 1.6;'>
                <b style='color: #0066cc;'>标准化得分：</b><br>
                <span style='font-family: Courier New; font-size: 11px;'>
                CO: {S[0]:.3f}<br>
                温度: {S[1]:.3f}<br>
                O₂: {S[2]:.3f}<br>
                风速: {S[3]:.3f}<br>
粉尘: {S[4]:.3f}
                </span>
            </div>
            """
            self.sensor_labels[sensor_id]['standardized'].setText(standardized_html)

            # 更新超标警告显示（使用HTML格式，更紧凑）
            warning_label = self.sensor_labels[sensor_id]['warning']
            if score_info['exceeds']:
                warning_items = "<br>".join([f"⚠ {w}" for w in score_info['exceeds']])
                warning_html = f"""
                <div style='font-size: 11px; line-height: 1.5; color: #d32f2f;'>
                    <b style='color: #c62828;'>⚠ 警告：</b><br>
                    {warning_items}
                </div>
                """
                warning_label.setText(warning_html)
                warning_label.setVisible(True)
            else:
                warning_label.setVisible(False)

    def create_sensor_groups(self):
        """创建传感器显示板块（只创建一次）"""
        self.sensor_groups = {}
        self.sensor_labels = {}

        # 为每个传感器创建显示板块
        row, col = 0, 0
        for sensor_id in sorted(SENSOR_NETWORK.keys()):
            # 创建传感器板块
            sensor_group = QGroupBox(f"{sensor_id} - {SENSOR_NETWORK[sensor_id]['location']}")
            sensor_layout = QVBoxLayout(sensor_group)
            sensor_layout.setSpacing(5)
            sensor_layout.setContentsMargins(8, 8, 8, 8)

            # 环境得分显示
            score_label = QLabel("环境得分: 0.000 (未知)")
            score_label.setFont(QFont("Arial", 10, QFont.Bold))
            sensor_layout.addWidget(score_label)

            # 创建左右两栏布局
            horizontal_layout = QHBoxLayout()
            horizontal_layout.setSpacing(10)

            # 左栏：传感器数据
            left_column = QVBoxLayout()
            left_column.setSpacing(2)
            data_label = QLabel("CO: 0.0 mg/m3\n温度: 0.0 ℃\nO₂: 0.0 %\n风速: 0.00 m/s\n粉尘: 0.0 mg/m3\n里程: 未知")
            data_label.setFont(QFont("Courier New", 9))
            data_label.setStyleSheet("padding: 3px; line-height: 1.4;")
            left_column.addWidget(data_label)
            left_column.addStretch()

            # 右栏：标准化得分 + 警告
            right_column = QVBoxLayout()
            right_column.setSpacing(5)
            
            # 标准化得分显示（使用HTML表格实现紧凑布局）
            standardized_label = QLabel()
            standardized_label.setFont(QFont("Courier New", 8))
            standardized_label.setStyleSheet("padding: 3px; background-color: #f8f8f8; border-radius: 3px;")
            standardized_label.setWordWrap(True)
            standardized_html = """
            <div style='font-size: 12px; line-height: 1.6;'>
                <b style='color: #0066cc;'>标准化得分：</b><br>
                <span style='font-family: Courier New; font-size: 11px;'>
                CO: 0.000<br>
                温度: 0.000<br>
                O₂: 0.000<br>
                风速: 0.000<br>
                粉尘: 0.000
                </span>
            </div>
            """
            standardized_label.setText(standardized_html)
            right_column.addWidget(standardized_label)

            # 超标警告显示
            warning_label = QLabel("")
            warning_label.setStyleSheet("color: red; font-size: 11px; font-weight: bold; padding: 3px;")
            warning_label.setWordWrap(True)
            warning_label.setVisible(False)
            right_column.addWidget(warning_label)
            
            right_column.addStretch()

            # 将左右栏添加到水平布局
            horizontal_layout.addLayout(left_column, 3)  # 左栏占比3
            horizontal_layout.addLayout(right_column, 2)  # 右栏占比2

            sensor_layout.addLayout(horizontal_layout)

            # 存储标签引用
            self.sensor_labels[sensor_id] = {
                'score': score_label,
                'data': data_label,
                'standardized': standardized_label,
                'warning': warning_label
            }

            # 添加到网格布局
            self.sensor_grid_layout.addWidget(sensor_group, row, col)
            self.sensor_groups[sensor_id] = sensor_group

            # 更新行列位置
            col += 1
            if col > 2:  # 每行3个传感器
                col = 0
                row += 1

    def update_control_decision_display(self, control_result):
        """
        更新控制决策显示
        参数: control_result - 控制决策结果
        """
        # 环境等级描述
        env_level = control_result.get('env_level', 1)
        env_desc_map = {1: "劣", 2: "中下", 3: "中等", 4: "良", 5: "优"}
        env_desc = env_desc_map.get(env_level, "未知")
        
        # 使用HTML格式化，突出关键信息
        decision_text = f"""
<div style='line-height: 2.0; padding: 5px;'>
<p style='font-size: 14px; color: #000000; margin: 6px 0;'><b>控制决策基于最低分传感器:</b> <span style='font-weight: bold; color: #0066cc;'>{control_result['controlling_sensor']}</span></p>

<div style='background-color: #e8f4f8; padding: 12px; margin: 10px 0; border-left: 5px solid #0066cc; border-radius: 4px;'>
<p style='font-size: 15px; font-weight: bold; color: #000000; margin: 4px 0 8px 0;'>
最终输出结果
</p>
<table style='width: 100%; font-size: 14px; margin-top: 8px; color: #000000; border-collapse: collapse;'>
<tr>
  <td style='padding: 6px 10px; width: 25%;'><b>环境得分Q:</b></td>
  <td style='padding: 6px 10px; font-weight: bold; color: #0066cc; width: 25%;'>{control_result['min_score']:.3f}</td>
  <td style='padding: 6px 10px; width: 25%;'><b>环境等级:</b></td>
  <td style='padding: 6px 10px; font-weight: bold; color: #0066cc; width: 25%;'>第{env_level}级（{env_desc}）</td>
</tr>
<tr>
  <td style='padding: 6px 10px;'><b>计算频率:</b></td>
  <td style='padding: 6px 10px; font-weight: bold;'>{control_result.get('calculated_sub_freq', control_result['sub_fan_freq']):.1f} Hz</td>
  <td style='padding: 6px 10px;'><b>实际频率:</b></td>
  <td style='padding: 6px 10px; font-weight: bold; color: #d32f2f;'>{control_result['sub_fan_freq']:.1f} Hz</td>
</tr>
<tr>
  <td style='padding: 6px 10px;'><b>频率差值:</b></td>
  <td style='padding: 6px 10px; font-weight: bold;'>{abs(control_result.get('calculated_sub_freq', control_result['sub_fan_freq']) - control_result['sub_fan_freq']):.1f} Hz {'(已调整)' if abs(control_result.get('calculated_sub_freq', control_result['sub_fan_freq']) - control_result['sub_fan_freq']) >= 3 else '(死区内)'}</td>
  <td style='padding: 6px 10px;'><b>掘进里程:</b></td>
  <td style='padding: 6px 10px; font-weight: bold;'>{control_result.get('mileage_key', control_result['mileage'])}</td>
</tr>
<tr>
  <td style='padding: 6px 10px;'><b>主风机频率:</b></td>
  <td style='padding: 6px 10px; font-weight: bold; color: #d32f2f;'>{control_result['main_fan_freq']:.1f} Hz</td>
  <td style='padding: 6px 10px;'><b>死区阈值:</b></td>
  <td style='padding: 6px 10px; font-weight: bold;'>±3 Hz</td>
</tr>
</table>
</div>

<div style='background-color: #f8f9fa; padding: 12px; margin: 10px 0; border-left: 5px solid #4CAF50; border-radius: 4px;'>
<p style='font-size: 15px; font-weight: bold; color: #000000; margin: 4px 0 8px 0;'>
过程参数
</p>
<p style='font-size: 14px; margin: 5px 0; color: #000000; line-height: 1.8;'><b>控制模式:</b> {'自动' if self.control_mode == 'auto' else '手动'}</p>
<p style='font-size: 14px; margin: 5px 0; color: #000000; line-height: 1.8;'><b>权重模式:</b> {self.data_reader.current_weight_mode}</p>
<p style='font-size: 13px; color: #666; margin: 5px 0; line-height: 1.6;'>{self.data_reader.weight_change_reason}</p>
</div>
</div>
        """.strip()

        # 添加死区提示
        if 'freq_dead_zone_applied' in control_result and control_result['freq_dead_zone_applied']:
            decision_text += "<p style='color: #000000; font-size: 14px; margin: 8px 0; padding: 8px; background-color: #fff3cd; border-radius: 4px;'><b>频率死区:</b> 变化小于3Hz，维持当前频率</p>"

        # 添加压力联动信息
        if 'pressure_adjusted' in control_result and control_result['pressure_adjusted']:
            decision_text += f"<p style='color: #d32f2f; font-size: 14px; margin: 8px 0; font-weight: bold; padding: 8px; background-color: #ffebee; border-radius: 4px;'>[压力联动] {control_result.get('pressure_message', '')}</p>"

        # 添加功耗信息
        if 'total_power' in control_result:
            avg_pressure = (self.pressure_sensor_1 + self.pressure_sensor_2) / 2
            decision_text += f"""
<div style='background-color: #fff8e1; padding: 12px; margin: 10px 0; border-left: 5px solid #FFA726; border-radius: 4px;'>
<p style='font-size: 15px; font-weight: bold; color: #000000; margin: 4px 0 8px 0;'>
能耗与压力监测
</p>
<table style='width: 100%; font-size: 14px; margin-top: 8px; color: #000000; border-collapse: collapse;'>
<tr>
  <td style='padding: 6px 10px; width: 25%;'><b>总功耗:</b></td>
  <td style='padding: 6px 10px; font-weight: bold; color: #d32f2f; width: 25%;'>{control_result['total_power']:.2f} kW</td>
  <td style='padding: 6px 10px; width: 25%;'><b>主风机:</b></td>
  <td style='padding: 6px 10px; font-weight: bold; width: 25%;'>{control_result['main_power']:.2f} kW</td>
</tr>
<tr>
  <td style='padding: 6px 10px;'><b>子风机:</b></td>
  <td style='padding: 6px 10px; font-weight: bold;'>{control_result['sub_power']:.2f} kW</td>
  <td style='padding: 6px 10px;'><b>平均压力:</b></td>
  <td style='padding: 6px 10px; font-weight: bold;'>{avg_pressure:.3f} MPa</td>
</tr>
<tr>
  <td style='padding: 6px 10px;'><b>压力传感器1:</b></td>
  <td style='padding: 6px 10px;'>{self.pressure_sensor_1:.3f} MPa</td>
  <td style='padding: 6px 10px;'><b>压力传感器2:</b></td>
  <td style='padding: 6px 10px;'>{self.pressure_sensor_2:.3f} MPa</td>
</tr>
</table>
</div>
            """

        # 注释掉紧急升档和降档的显示，简化界面
        # if control_result.get('emergency_upgrade', False):
        #     decision_text += "<p style='color: #fff; font-size: 14px; font-weight: bold; margin: 8px 0; background-color: #d32f2f; padding: 10px; border-radius: 4px;'>[紧急升档] 检测到危险指标，系统已自动升档加强通风</p>"

        # if control_result.get('can_drop_to_base', False):
        #     decision_text += "<p style='color: #2e7d32; font-size: 14px; margin: 8px 0; padding: 8px; background-color: #e8f5e9; border-radius: 4px;'>✓ 所有指标达标，可降至基础档运行</p>"
        
        decision_text += "</div>"

        self.control_decision_label.setText(decision_text)

        # 更新环境等级进度条
        self.progress_bar.setValue(control_result['env_level'])

    def update_fans_display(self):
        """
        更新6台风机实时监测显示
        使用网格布局：主风机横排2个，子风机2×2网格
        注意：M2主风机数据与M1同步（相当于复制一台）
        """
        if not hasattr(self, 'fan_display_labels'):
            return
        
        # 更新每个风机的显示卡片
        for fan_id in sorted(self.fans_runtime_data.keys()):
            if fan_id not in self.fan_display_labels:
                continue
            
            # M2主风机的数据使用M1的数据（两台主风机状态一样）
            if fan_id == 'M2' and 'M1' in self.fans_runtime_data:
                fan_data = self.fans_runtime_data['M1']
            else:
                fan_data = self.fans_runtime_data[fan_id]
                
            fan_config = FAN_NETWORK[fan_id]
            
            # 根据风机类型设置样式
            if '主' in fan_config['name']:
                bg_color = '#e3f2fd'  # 蓝色系
                title_color = '#1976d2'
            else:
                bg_color = '#f3e5f5'  # 紫色系
                title_color = '#7b1fa2'
            
            # 风机名称和品牌
            fan_desc = f"{fan_config.get('brand', fan_config['type'])}" if 'brand' in fan_config else fan_config['type']
            
            # 状态中文显示和颜色
            status_map = {'running': ('运行中', '#4caf50'), 'standby': ('待机', '#ff9800'), 'fault': ('故障', '#f44336')}
            status_cn, status_color = status_map.get(fan_config['status'], (fan_config['status'], '#666'))
            
            # 构建风机卡片HTML（紧凑版）
            fan_html = f"""
            <div style='background-color: {bg_color}; border-radius: 6px; padding: 6px; height: 100%;'>
                <div style='font-size: 13px; font-weight: bold; color: {title_color}; margin-bottom: 4px; border-bottom: 2px solid {title_color}; padding-bottom: 3px;'>
                    {fan_config['name']} <span style='font-size: 10px; color: #666;'>({fan_desc})</span>
                </div>
                <div style='font-size: 12px; line-height: 1.6; color: #000;'>
                    <div><b>频率：</b><span style='color: #d32f2f; font-weight: bold;'>{fan_data.frequency:.1f} Hz</span></div>
                    <div><b>转速：</b>{fan_data.speed:.0f} r/min</div>
                    <div><b>风量：</b>{fan_data.airflow:.1f} m³/min</div>
                    <div><b>风压：</b>{fan_data.pressure:.1f} Pa</div>
                    <div><b>功率：</b><span style='color: #d32f2f; font-weight: bold;'>{fan_data.power:.2f} kW</span></div>
                    <div style='margin-top: 3px; padding: 2px; background-color: rgba(255,255,255,0.6); border-radius: 3px; text-align: center;'>
                        <span style='color: {status_color}; font-weight: bold; font-size: 11px;'>● {status_cn}</span>
                    </div>
                </div>
            </div>
            """
            
            self.fan_display_labels[fan_id].setText(fan_html)

    # 其余UI相关方法保持不变...
    def init_ui(self):
        """初始化用户界面"""
        # 创建中央部件
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)

        # 左侧控制面板使用可滚动区域，防止窗口变小时内容被压扁
        left_scroll = QScrollArea()
        left_scroll.setWidgetResizable(True)

        left_widget = QWidget()
        left_widget.setMinimumWidth(380)     # 可以稍微设大一点，字会更舒展
        # 不再设置最大宽度，让用户放大窗口时左侧也能变宽
        left_layout = QVBoxLayout(left_widget)

        left_scroll.setWidget(left_widget)

        # ==================== ✅ 系统运行控制区域（实际系统） ====================
        data_group = QGroupBox("系统运行控制")
        data_layout = QVBoxLayout(data_group)

        # 系统状态信息
        self.data_info_label = QLabel("系统就绪 - 请配置通信参数后启动")
        self.data_info_label.setWordWrap(True)
        self.data_info_label.setStyleSheet("color: #666; font-size: 12px;")

        # 连接状态显示
        connection_group = QGroupBox("通信状态")
        connection_layout = QVBoxLayout(connection_group)
        
        self.sensor_status_label = QLabel("传感器: 未连接")
        self.sensor_status_label.setStyleSheet("color: gray; font-weight: bold;")
        
        self.plc_status_label = QLabel("PLC: 未连接")
        self.plc_status_label.setStyleSheet("color: gray; font-weight: bold;")
        
        connection_layout.addWidget(self.sensor_status_label)
        connection_layout.addWidget(self.plc_status_label)

        # 通信配置按钮
        self.config_comm_btn = QPushButton("⚙ 通信配置")
        self.config_comm_btn.clicked.connect(self.open_communication_config)
        self.config_comm_btn.setStyleSheet(
            "background-color: #3498db; color: white; "
            "font-size: 13px; padding: 8px; font-weight: bold;"
        )

        # 系统控制按钮
        control_layout = QVBoxLayout()
        
        # 启动/停止按钮
        self.start_system_btn = QPushButton("▶ 启动系统")
        self.start_system_btn.clicked.connect(self.toggle_system)
        self.start_system_btn.setStyleSheet(
            "background-color: #27ae60; color: white; "
            "font-size: 14px; padding: 12px; font-weight: bold;"
        )

        # 紧急停机按钮
        self.emergency_btn = QPushButton("⚠ 紧急停机")
        self.emergency_btn.clicked.connect(self.emergency_shutdown)
        self.emergency_btn.setStyleSheet(
            "background-color: #e74c3c; color: white; "
            "font-size: 13px; padding: 10px; font-weight: bold;"
        )

        # 保存历史数据按钮
        self.save_data_btn = QPushButton("💾 保存历史数据")
        self.save_data_btn.clicked.connect(self.save_history_data)
        self.save_data_btn.setStyleSheet(
            "background-color: #95a5a6; color: white; "
            "font-size: 12px; padding: 8px;"
        )

        control_layout.addWidget(self.start_system_btn)
        control_layout.addWidget(self.emergency_btn)
        control_layout.addWidget(self.save_data_btn)

        # 文件投递模式配置
        file_input_group = QGroupBox("文件投递模式")
        file_input_layout = QVBoxLayout(file_input_group)
        file_input_layout.setSpacing(6)
        file_input_layout.setContentsMargins(8, 8, 8, 8)

        self.file_input_checkbox = QCheckBox("启用文件夹轮询")
        self.file_input_checkbox.setChecked(self.file_input_enabled)
        self.file_input_checkbox.stateChanged.connect(self.on_file_input_toggled)

        file_path_layout = QHBoxLayout()
        file_path_layout.setSpacing(5)
        file_path_label = QLabel("监测目录:")
        self.file_input_path_input = QLineEdit(self.file_input_path)
        self.file_input_path_input.setPlaceholderText("选择包含传感器JSON数据的文件夹")
        self.file_input_path_input.textChanged.connect(self.on_file_input_path_changed)
        browse_file_btn = QPushButton("浏览")
        browse_file_btn.setMaximumWidth(60)
        browse_file_btn.clicked.connect(self.browse_file_input_dir)
        file_path_layout.addWidget(file_path_label)
        file_path_layout.addWidget(self.file_input_path_input)
        file_path_layout.addWidget(browse_file_btn)

        self.file_input_status_label = QLabel("未启用")
        self.file_input_status_label.setWordWrap(True)
        self.file_input_status_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        self.file_input_status_label.setStyleSheet(
            "color: gray; font-size: 11px; font-family: 'Microsoft YaHei';")

        file_input_layout.addWidget(self.file_input_checkbox)
        file_input_layout.addLayout(file_path_layout)
        file_input_layout.addWidget(self.file_input_status_label)

        # 数据自动保存配置
        auto_save_group = QGroupBox("数据自动保存")
        auto_save_layout = QVBoxLayout(auto_save_group)
        
        # 开关
        self.auto_save_checkbox = QCheckBox("启用自动保存")
        self.auto_save_checkbox.setChecked(False)
        self.auto_save_checkbox.stateChanged.connect(self.on_auto_save_toggled)
        
        # 保存路径
        path_layout = QHBoxLayout()
        path_label = QLabel("保存路径:")
        self.save_path_input = QLineEdit()
        self.save_path_input.setPlaceholderText("选择数据保存目录...")
        self.save_path_input.setReadOnly(True)
        
        browse_btn = QPushButton("浏览")
        browse_btn.clicked.connect(self.browse_save_path)
        browse_btn.setMaximumWidth(60)
        
        path_layout.addWidget(path_label)
        path_layout.addWidget(self.save_path_input)
        path_layout.addWidget(browse_btn)
        
        # 保存间隔
        interval_layout = QHBoxLayout()
        interval_label = QLabel("保存间隔:")
        self.save_interval_spinbox = QSpinBox()
        self.save_interval_spinbox.setRange(1, 3600)
        self.save_interval_spinbox.setValue(60)
        self.save_interval_spinbox.setSuffix(" 秒")
        self.save_interval_spinbox.setToolTip("每隔多少秒保存一次数据（建议60-300秒）")
        
        interval_layout.addWidget(interval_label)
        interval_layout.addWidget(self.save_interval_spinbox)
        interval_layout.addStretch()
        
        # 状态显示
        self.auto_save_status_label = QLabel("未保存")
        self.auto_save_status_label.setStyleSheet("color: gray; font-size: 11px;")
        
        auto_save_layout.addWidget(self.auto_save_checkbox)
        auto_save_layout.addLayout(path_layout)
        auto_save_layout.addLayout(interval_layout)
        auto_save_layout.addWidget(self.auto_save_status_label)

        # 添加到主布局
        data_layout.addWidget(self.data_info_label)
        data_layout.addWidget(connection_group)
        data_layout.addWidget(self.config_comm_btn)
        data_layout.addLayout(control_layout)
        data_layout.addWidget(file_input_group)
        data_layout.addWidget(auto_save_group)

        # 权重配置区域
        weight_group = QGroupBox("权重配置")
        weight_layout = QVBoxLayout(weight_group)
        weight_layout.setContentsMargins(5, 10, 5, 5)
        weight_layout.setSpacing(5)

        self.weight_tabs = QTabWidget()
        self.weight_tabs.setMaximumHeight(240)  # 放大高度，确保滑动条完整显示

        # 预设模式标签页
        preset_tab = QWidget()
        preset_layout = QVBoxLayout(preset_tab)
        preset_layout.setContentsMargins(8, 5, 8, 5)
        preset_layout.setSpacing(5)

        preset_label = QLabel("选择预设模式:")
        preset_label.setStyleSheet("font-size: 12px; color: #333;")
        self.preset_combo = QComboBox()
        self.preset_combo.addItems(PRESET_WEIGHTS.keys())
        self.preset_combo.currentTextChanged.connect(self.on_preset_changed)
        self.preset_combo.setStyleSheet("font-size: 12px; padding: 3px;")

        preset_layout.addWidget(preset_label)
        preset_layout.addWidget(self.preset_combo)
        preset_layout.addStretch()

        # 滑动条模式标签页
        slider_tab = QWidget()
        slider_layout = QVBoxLayout(slider_tab)
        slider_layout.setContentsMargins(5, 5, 5, 5)
        slider_layout.setSpacing(3)

        self.slider_panel = WeightAdjustmentPanel(self)
        slider_layout.addWidget(self.slider_panel)
        slider_layout.addStretch()

        # 专业模式标签页
        custom_tab = QWidget()
        custom_layout = QVBoxLayout(custom_tab)
        custom_layout.setContentsMargins(8, 5, 8, 5)
        custom_layout.setSpacing(5)

        custom_label = QLabel("专业权重配置:")
        custom_label.setStyleSheet("font-size: 12px; color: #333;")
        self.custom_edit_btn = QPushButton("打开专业权重编辑器")
        self.custom_edit_btn.clicked.connect(self.open_professional_editor)
        self.custom_edit_btn.setStyleSheet("font-size: 12px; padding: 5px;")

        custom_layout.addWidget(custom_label)
        custom_layout.addWidget(self.custom_edit_btn)
        custom_layout.addStretch()

        self.weight_tabs.addTab(preset_tab, "预设模式")
        self.weight_tabs.addTab(slider_tab, "滑动条调节")
        self.weight_tabs.addTab(custom_tab, "专业配置")
        self.weight_tabs.currentChanged.connect(self.on_weight_tab_changed)
        weight_layout.addWidget(self.weight_tabs)

        self.current_weights_label = QLabel()
        self.current_weights_label.setWordWrap(True)
        self.current_weights_label.setStyleSheet("font-size: 10px; color: #000000; padding: 4px; background-color: #f8f9fa; border-radius: 3px;")
        self.update_weights_display()
        weight_layout.addWidget(self.current_weights_label)

        # 系统控制面板
        control_panel_group = QGroupBox("系统控制")
        control_panel_layout = QVBoxLayout(control_panel_group)
        control_panel_layout.setContentsMargins(8, 10, 8, 8)
        control_panel_layout.setSpacing(5)

        # 运行模式切换
        mode_label = QLabel("运行模式:")
        mode_label.setStyleSheet("font-size: 12px;")
        self.mode_combo = QComboBox()
        self.mode_combo.addItems(['环保模式', '节能模式'])
        self.mode_combo.setCurrentText('环保模式')
        self.mode_combo.currentTextChanged.connect(self.on_mode_changed)
        self.mode_combo.setStyleSheet("font-size: 12px; padding: 3px;")

        mode_layout = QHBoxLayout()
        mode_layout.setSpacing(5)
        mode_layout.addWidget(mode_label)
        mode_layout.addWidget(self.mode_combo)
        control_panel_layout.addLayout(mode_layout)

        # 控制模式切换
        control_mode_label = QLabel("控制模式:")
        control_mode_label.setStyleSheet("font-size: 12px;")
        self.control_mode_combo = QComboBox()
        self.control_mode_combo.addItems(['自动', '手动'])
        self.control_mode_combo.setCurrentText('自动')
        self.control_mode_combo.currentTextChanged.connect(self.on_control_mode_changed)
        self.control_mode_combo.setStyleSheet("font-size: 12px; padding: 3px;")

        control_mode_layout = QHBoxLayout()
        control_mode_layout.setSpacing(5)
        control_mode_layout.addWidget(control_mode_label)
        control_mode_layout.addWidget(self.control_mode_combo)
        control_panel_layout.addLayout(control_mode_layout)

        # 权限级别
        permission_label = QLabel("当前权限:")
        permission_label.setStyleSheet("font-size: 12px;")
        self.permission_combo = QComboBox()
        self.permission_combo.addItems(['高级权限', '中级权限', '低级权限'])
        self.permission_combo.setCurrentText('高级权限')
        self.permission_combo.currentTextChanged.connect(self.on_permission_changed)
        self.permission_combo.setStyleSheet("font-size: 12px; padding: 3px;")

        permission_layout = QHBoxLayout()
        permission_layout.setSpacing(5)
        permission_layout.addWidget(permission_label)
        permission_layout.addWidget(self.permission_combo)
        control_panel_layout.addLayout(permission_layout)

        # 掘进里程控制
        mileage_group = QGroupBox("掘进里程设置")
        mileage_group.setStyleSheet("""
            QGroupBox {
                font-size: 12px;
                font-weight: bold;
                color: #000000;
                border: 2px solid #cccccc;
                border-radius: 5px;
                margin-top: 10px;
                padding-top: 10px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px;
            }
        """)
        mileage_layout = QVBoxLayout(mileage_group)
        mileage_layout.setContentsMargins(8, 5, 8, 8)
        mileage_layout.setSpacing(5)
        
        # 里程段选择
        mileage_select_layout = QHBoxLayout()
        mileage_select_layout.setSpacing(5)
        mileage_label = QLabel("掘进里程段:")
        mileage_label.setStyleSheet("font-size: 12px; color: #000000;")
        self.mileage_combo = QComboBox()
        self.mileage_combo.addItems(['0-300m (初期)', '300-800m (前期)', '800-1300m (中期)', 
                                      '1300-1800m (后期)', '1800-2100m (末期)'])
        self.mileage_combo.setCurrentIndex(2)  # 默认中期
        self.mileage_combo.currentIndexChanged.connect(self.on_mileage_changed)
        self.mileage_combo.setStyleSheet("font-size: 12px; padding: 3px;")
        mileage_select_layout.addWidget(mileage_label)
        mileage_select_layout.addWidget(self.mileage_combo)
        mileage_layout.addLayout(mileage_select_layout)
        
        # 里程段参数显示
        self.mileage_info_label = QLabel()
        self.mileage_info_label.setTextFormat(Qt.RichText)
        self.mileage_info_label.setStyleSheet("padding: 8px; background-color: #f8f9fa; border-radius: 4px; font-size: 11px;")
        self.mileage_info_label.setWordWrap(True)
        self.mileage_info_label.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Preferred)
        self.update_mileage_info_display()
        mileage_layout.addWidget(self.mileage_info_label)
        
        control_panel_layout.addWidget(mileage_group)

        # 压力传感器状态
        pressure_group = QGroupBox("风仓压力监测")
        pressure_group.setStyleSheet("""
            QGroupBox {
                font-size: 12px;
                font-weight: bold;
                color: #000000;
                border: 2px solid #cccccc;
                border-radius: 5px;
                margin-top: 10px;
                padding-top: 10px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px;
            }
        """)
        pressure_layout = QVBoxLayout(pressure_group)
        pressure_layout.setContentsMargins(8, 5, 8, 8)
        pressure_layout.setSpacing(5)
        
        # 平均压力
        avg_pressure = (self.pressure_sensor_1 + self.pressure_sensor_2) / 2
        self.pressure_avg_label = QLabel()
        self.pressure_avg_label.setText(f"<div style='text-align: center;'><b style='font-size: 13px; color: #000000;'>平均值：{avg_pressure:.3f} MPa</b></div>")
        self.pressure_avg_label.setTextFormat(Qt.RichText)
        self.pressure_avg_label.setAlignment(Qt.AlignCenter)
        self.pressure_avg_label.setStyleSheet("padding: 6px; background-color: #f8f9fa; border-radius: 4px;")
        pressure_layout.addWidget(self.pressure_avg_label)
        
        # 详细传感器数据
        self.pressure_info_label = QLabel()
        self.pressure_info_label.setText(
            f"<div style='padding: 8px; line-height: 2.0;'>"
            f"<div style='margin-bottom: 6px;'>"
            f"<span style='font-size: 13px; color: #333;'>传感器1：</span>"
            f"<span style='font-size: 14px; font-weight: bold; color: #000;'>{self.pressure_sensor_1:.3f} MPa</span>"
            f"</div>"
            f"<div>"
            f"<span style='font-size: 13px; color: #333;'>传感器2：</span>"
            f"<span style='font-size: 14px; font-weight: bold; color: #000;'>{self.pressure_sensor_2:.3f} MPa</span>"
            f"</div>"
            f"</div>"
        )
        self.pressure_info_label.setTextFormat(Qt.RichText)
        self.pressure_info_label.setStyleSheet("background-color: #f8f9fa; border-radius: 4px;")
        pressure_layout.addWidget(self.pressure_info_label)
        
        # 压力状态指示
        self.pressure_status_label = QLabel()
        pressure_status = "正常" if avg_pressure >= 0.15 else ("偏低" if avg_pressure >= 0.10 else "严重不足")
        self.pressure_status_label.setText(f"<div style='text-align: center; font-size: 13px; font-weight: bold; color: #000000; padding: 6px;'>状态：{pressure_status}</div>")
        self.pressure_status_label.setTextFormat(Qt.RichText)
        self.pressure_status_label.setAlignment(Qt.AlignCenter)
        self.pressure_status_label.setStyleSheet("padding: 5px; background-color: #f8f9fa; border-radius: 4px;")
        pressure_layout.addWidget(self.pressure_status_label)
        
        # 主风机档位和持续时间显示
        self.pressure_tier_label = QLabel()
        self.pressure_tier_label.setText(
            f"<div style='padding: 8px; line-height: 1.8;'>"
            f"<div style='text-align: center; margin-bottom: 6px;'>"
            f"<span style='font-size: 13px; color: #333;'>主风机档位：</span>"
            f"<span style='font-size: 13px; font-weight: bold; color: #000;'>第1档（基础运行）</span>"
            f"</div>"
            f"<div style='text-align: center; font-size: 12px; color: #666;'>"
            f"持续时间：0秒"
            f"</div>"
            f"</div>"
        )
        self.pressure_tier_label.setTextFormat(Qt.RichText)
        self.pressure_tier_label.setStyleSheet("background-color: #f8f9fa; border-radius: 4px; margin-top: 5px;")
        pressure_layout.addWidget(self.pressure_tier_label)
        
        control_panel_layout.addWidget(pressure_group)

        left_layout.addWidget(data_group)
        left_layout.addWidget(weight_group)
        left_layout.addWidget(control_panel_group)
        left_layout.addStretch()

        # 右侧结果显示区域
        self.right_tabs = QTabWidget()

        # 第一页：多传感器监控
        multi_sensor_tab = QWidget()
        multi_sensor_layout = QVBoxLayout(multi_sensor_tab)

        # 创建传感器网格布局
        sensor_grid_group = QGroupBox("6传感器监控网络")
        self.sensor_grid_layout = QGridLayout(sensor_grid_group)
        multi_sensor_layout.addWidget(sensor_grid_group)

        # 创建水平布局来放置控制决策和风机实时监测
        bottom_horizontal_layout = QHBoxLayout()
        bottom_horizontal_layout.setSpacing(10)

        # 左侧：控制决策显示
        control_decision_group = QGroupBox("控制决策")
        control_decision_layout = QVBoxLayout(control_decision_group)
        
        # 使用滚动区域以防内容过多
        decision_scroll = QScrollArea()
        decision_scroll.setWidgetResizable(True)
        decision_scroll.setStyleSheet("QScrollArea { border: none; background-color: transparent; }")
        decision_scroll.setMaximumHeight(550)  # 限制最大高度，与风机监测板块匹配
        
        self.control_decision_label = QLabel("控制决策信息将在此显示")
        self.control_decision_label.setWordWrap(True)
        self.control_decision_label.setTextFormat(Qt.RichText)
        self.control_decision_label.setStyleSheet(
            "padding: 10px; background-color: #ffffff; border: 1px solid #cccccc; border-radius: 5px;")
        
        decision_scroll.setWidget(self.control_decision_label)
        control_decision_layout.addWidget(decision_scroll)

        # 环境等级显示进度条（1-5级）
        gear_bar_layout = QHBoxLayout()
        gear_bar_label = QLabel("当前环境等级：")
        gear_bar_label.setStyleSheet("font-size: 13px; font-weight: bold;")
        self.progress_bar = QProgressBar()
        self.progress_bar.setRange(1, 5)
        self.progress_bar.setMinimumHeight(30)
        self.progress_bar.setFormat("环境等级 %v / 5")
        gear_bar_layout.addWidget(gear_bar_label)
        gear_bar_layout.addWidget(self.progress_bar, 1)
        control_decision_layout.addLayout(gear_bar_layout)

        # 设置控制决策的宽度
        control_decision_group.setMinimumWidth(500)
        
        # 将控制决策添加到水平布局
        bottom_horizontal_layout.addWidget(control_decision_group, 3)  # 占3份

        # 右侧：风机实时监测面板（网格布局）
        fans_group = QGroupBox("风机实时监测")
        fans_group.setStyleSheet("""
            QGroupBox {
                font-size: 14px;
                font-weight: bold;
                color: #000000;
                border: 2px solid #0066cc;
                border-radius: 5px;
                margin-top: 10px;
                padding-top: 10px;
                background-color: #fafafa;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px;
            }
        """)
        fans_main_layout = QVBoxLayout(fans_group)
        fans_main_layout.setContentsMargins(8, 8, 8, 8)
        fans_main_layout.setSpacing(8)
        
        # 不使用滚动区域，直接显示所有内容
        fans_container_layout = QVBoxLayout()
        fans_container_layout.setSpacing(6)
        fans_container_layout.setContentsMargins(0, 0, 0, 0)
        
        # 主风机区域标题
        main_fans_title = QLabel("主风机")
        main_fans_title.setStyleSheet("font-size: 13px; font-weight: bold; color: #1976d2; padding: 5px; background-color: #e3f2fd; border-radius: 3px;")
        fans_container_layout.addWidget(main_fans_title)
        
        # 主风机网格布局（1行2列）
        main_fans_grid = QGridLayout()
        main_fans_grid.setSpacing(8)
        main_fans_grid.setContentsMargins(0, 0, 0, 0)
        
        # 子风机区域标题
        sub_fans_title = QLabel("子风机")
        sub_fans_title.setStyleSheet("font-size: 13px; font-weight: bold; color: #7b1fa2; padding: 5px; background-color: #f3e5f5; border-radius: 3px;")
        
        # 子风机网格布局（2行2列）
        sub_fans_grid = QGridLayout()
        sub_fans_grid.setSpacing(8)
        sub_fans_grid.setContentsMargins(0, 0, 0, 0)
        
        # 创建风机显示标签字典
        self.fan_display_labels = {}
        
        # 主风机：M1和M2（横排）
        main_fan_ids = ['M1', 'M2']
        for idx, fan_id in enumerate(main_fan_ids):
            fan_label = QLabel()
            fan_label.setTextFormat(Qt.RichText)
            fan_label.setWordWrap(True)
            fan_label.setStyleSheet("background-color: white; border-radius: 8px; padding: 5px;")
            fan_label.setMinimumHeight(140)  # 减小高度，让内容更紧凑
            fan_label.setMaximumHeight(160)
            # 设置初始内容
            fan_config = FAN_NETWORK.get(fan_id, {})
            initial_html = f"""
            <div style='background-color: #e3f2fd; border-radius: 8px; padding: 10px; height: 100%;'>
                <div style='font-size: 14px; font-weight: bold; color: #1976d2; margin-bottom: 8px; border-bottom: 2px solid #1976d2; padding-bottom: 5px;'>
                    {fan_config.get('name', fan_id)}<br>
                    <span style='font-size: 11px; color: #666;'>正在初始化...</span>
                </div>
            </div>
            """
            fan_label.setText(initial_html)
            main_fans_grid.addWidget(fan_label, 0, idx)  # 第0行，第idx列
            self.fan_display_labels[fan_id] = fan_label
        
        fans_container_layout.addLayout(main_fans_grid)
        fans_container_layout.addWidget(sub_fans_title)
        
        # 子风机：S1, S2, S3, S4（2×2网格）
        sub_fan_ids = ['S1', 'S2', 'S3', 'S4']
        for idx, fan_id in enumerate(sub_fan_ids):
            fan_label = QLabel()
            fan_label.setTextFormat(Qt.RichText)
            fan_label.setWordWrap(True)
            fan_label.setStyleSheet("background-color: white; border-radius: 8px; padding: 5px;")
            fan_label.setMinimumHeight(140)  # 减小高度，让内容更紧凑
            fan_label.setMaximumHeight(160)
            # 设置初始内容
            fan_config = FAN_NETWORK.get(fan_id, {})
            initial_html = f"""
            <div style='background-color: #f3e5f5; border-radius: 8px; padding: 10px; height: 100%;'>
                <div style='font-size: 14px; font-weight: bold; color: #7b1fa2; margin-bottom: 8px; border-bottom: 2px solid #7b1fa2; padding-bottom: 5px;'>
                    {fan_config.get('name', fan_id)}<br>
                    <span style='font-size: 11px; color: #666;'>正在初始化...</span>
                </div>
            </div>
            """
            fan_label.setText(initial_html)
            row = idx // 2  # 行号：0或1
            col = idx % 2   # 列号：0或1
            sub_fans_grid.addWidget(fan_label, row, col)
            self.fan_display_labels[fan_id] = fan_label
        
        fans_container_layout.addLayout(sub_fans_grid)
        
        # 直接添加到主布局，不使用滚动
        fans_main_layout.addLayout(fans_container_layout)
        
        # 初始化风机显示
        self.update_fans_display()
        
        # 设置风机监测的宽度和高度
        fans_group.setMinimumWidth(480)
        fans_group.setMaximumWidth(700)
        fans_group.setMaximumHeight(630)  # 设置最大高度，与控制决策匹配
        
        # 将风机监测添加到水平布局
        bottom_horizontal_layout.addWidget(fans_group, 2)  # 占2份

        # 将水平布局添加到主布局
        multi_sensor_layout.addLayout(bottom_horizontal_layout)

        # 5档环境质量评估与风机频率映射 - 改为按钮弹窗形式
        mapping_button_layout = QHBoxLayout()
        self.show_mapping_btn = QPushButton("查看5档环境质量评估与风机频率映射详情")
        self.show_mapping_btn.setStyleSheet("""
            QPushButton {
                background-color: #4CAF50;
                color: white;
                font-size: 11px;
                font-weight: bold;
                padding: 10px 20px;
                border-radius: 5px;
                border: none;
            }
            QPushButton:hover {
                background-color: #45a049;
            }
            QPushButton:pressed {
                background-color: #3d8b40;
            }
        """)
        self.show_mapping_btn.clicked.connect(self.show_mapping_dialog)
        mapping_button_layout.addStretch()
        mapping_button_layout.addWidget(self.show_mapping_btn)
        mapping_button_layout.addStretch()
        multi_sensor_layout.addLayout(mapping_button_layout)

        # 第二页：数据可视化
        visualization_tab = QWidget()
        visualization_layout = QVBoxLayout(visualization_tab)
        self.data_viz_widget = MultiSensorVisualizationWidget()
        visualization_layout.addWidget(self.data_viz_widget)

        self.right_tabs.addTab(multi_sensor_tab, "多传感器监控")
        self.right_tabs.addTab(visualization_tab, "数据可视化")
        self.right_tabs.currentChanged.connect(self.on_visualization_tab_changed)

        # 使用分割器布局
        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(left_scroll)      # 这里换成 left_scroll
        splitter.addWidget(self.right_tabs)
        splitter.setSizes([420, 1000])       # 初始分配，可以自己调
        main_layout.addWidget(splitter)


    def load_data_file(self):
        """加载传感器数据文件"""
        file_path, _ = QFileDialog.getOpenFileName(
            self, "选择传感器数据文件", "", "CSV Files (*.csv);;All Files (*)")
        if file_path:
            success, message = self.data_reader.read_csv_file(file_path)
            if success:
                self.data_info_label.setText(f"已加载: {os.path.basename(file_path)} - {message}")
                if self.data_reader.current_multi_data.sensor_data:
                    control_result = self.get_fan_control_by_min_score(self.data_reader.current_multi_data)
                    self.update_multi_sensor_display(self.data_reader.current_multi_data, control_result)
                    self.update_control_decision_display(control_result)
                self.data_viz_widget.update_chart(self.data_reader.data_history)
                # 切换到传感器模式
                self.set_sensor_mode(True)
            else:
                QMessageBox.warning(self, "加载失败", message)

    def generate_sample_file(self):
        """生成包含异常数据的示例数据文件"""
        file_path, _ = QFileDialog.getSaveFileName(
            self, "保存示例数据文件", "multi_sensor_data_with_anomalies.csv", "CSV Files (*.csv)")
        if file_path:
            try:
                # 简化的示例数据生成
                base_time = datetime.now() - timedelta(seconds=100 * 10)
                sample_data = []

                for i in range(100):
                    timestamp = base_time + timedelta(seconds=i * 10)

                    for sensor_id in SENSOR_NETWORK.keys():
                        # 简单生成数据
                        data = {
                            'timestamp': timestamp.strftime("%Y-%m-%d %H:%M:%S"),
                            'sensor_id': sensor_id,
                            'CO': random.randint(5, 50),
                            'O2': round(random.uniform(20.0, 21.5), 1),
                            'dust': round(random.uniform(1, 10), 1),
                            'wind': round(random.uniform(0.3, 1.5), 1),
                            'temp': random.randint(20, 28),
                            'mileage': 100 + i * 15  # 从100m开始，每条记录增加15m（总共约2100m）
                        }
                        sample_data.append(data)

                df = pd.DataFrame(sample_data)
                df.to_csv(file_path, index=False)
                QMessageBox.information(self, "成功",
                                        f"多传感器示例数据文件已保存到: {file_path}\n共生成 {len(df)} 条数据")
            except Exception as e:
                QMessageBox.warning(self, "保存失败", f"无法保存文件: {str(e)}")

    def save_simulation_data(self):
        """保存模拟数据到文件"""
        if not self.data_reader.simulation_data:
            QMessageBox.warning(self, "无数据", "没有模拟数据可保存!")
            return

        file_path, _ = QFileDialog.getSaveFileName(
            self, "保存模拟数据", f"multi_sensor_simulation_data_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv",
            "CSV Files (*.csv)")
        if file_path:
            # 简化的保存逻辑
            try:
                data_list = []
                for item in self.data_reader.simulation_data:
                    for sensor_id, data in item.sensor_data.items():
                        score_info = item.individual_scores.get(sensor_id, {})
                        data_list.append({
                            'timestamp': item.timestamp.strftime("%Y-%m-%d %H:%M:%S"),
                            'sensor_id': sensor_id,
                            'CO_ppm': data['CO'],
                            'O2_percent': data['O2'],
                            'dust_mg_m3': data['dust'],
                            'wind_speed_m_s': data['wind'],
                            'temp_celsius': data['temp'],
                            'mileage': data['mileage'],
                            'Q_value': score_info.get('Q', 0),
                            'env_level': score_info.get('env_level', 1),  # 环境等级
                            'weight_mode': score_info.get('weight_mode', '未知'),
                            'control_mode': '自动' if self.control_mode == 'auto' else '手动',
                            'main_fan_freq': item.extra_data.get('main_fan_freq', getattr(self, 'main_fan_current_freq', 0)),
                            'sub_fan_freq': item.extra_data.get('sub_fan_freq', getattr(self, 'last_sub_fan_freq', 0)),
                            'calculated_sub_freq': item.extra_data.get('calculated_sub_freq', 0),
                            'pressure_tier': getattr(self, 'current_pressure_tier', 1),
                            'pressure_sensor_1': item.extra_data.get('pressure_sensor_1', getattr(self, 'pressure_sensor_1', 0)),
                            'pressure_sensor_2': item.extra_data.get('pressure_sensor_2', getattr(self, 'pressure_sensor_2', 0))
                        })

                df = pd.DataFrame(data_list)
                df.to_csv(file_path, index=False, encoding='utf-8-sig')
                QMessageBox.information(self, "成功", f"成功保存 {len(self.data_reader.simulation_data)} 条模拟数据")
            except Exception as e:
                QMessageBox.warning(self, "保存失败", f"保存模拟数据失败: {str(e)}")

    def set_sensor_mode(self, is_sensor_mode):
        """设置传感器模式或模拟模式"""
        if is_sensor_mode:
            self.set_weight_controls_enabled(True)
            self.start_simulation_btn.setEnabled(False)
            self.stop_simulation_btn.setEnabled(False)
            self.data_info_label.setText("传感器数据模式 - 可手动调整权重")
        else:
            self.set_weight_controls_enabled(False)
            self.start_simulation_btn.setEnabled(True)

    def set_weight_controls_enabled(self, enabled):
        """设置权重控件的启用状态"""
        self.weight_tabs.setEnabled(enabled)
        self.preset_combo.setEnabled(enabled)
        if hasattr(self, 'slider_panel'):
            for slider in self.slider_panel.sliders.values():
                slider.setEnabled(enabled)
        self.manual_weight_locked = not enabled

    def on_preset_changed(self, preset_name):
        """预设模式改变回调"""
        if preset_name in PRESET_WEIGHTS and not self.manual_weight_locked:
            self.current_weights = PRESET_WEIGHTS[preset_name].copy()
            self.weight_mode = "preset"
            self.data_reader.current_weight_mode = preset_name
            self.data_reader.weight_change_reason = "手动选择预设模式"
            self.update_weights_display()

    def on_weight_tab_changed(self, index):
        """权重标签页改变回调"""
        if self.manual_weight_locked:
            QMessageBox.information(self, "提示", "当前处于模拟模式，权重自动调整中，无法手动修改")
            return

        if index == 0:
            self.weight_mode = "preset"
            preset_name = self.preset_combo.currentText()
            self.on_preset_changed(preset_name)
        elif index == 1:
            self.weight_mode = "slider"
            self.update_weights_from_sliders()

    def on_weights_changed(self):
        """权重变化回调"""
        if not self.manual_weight_locked and self.weight_mode == "slider":
            self.update_weights_from_sliders()

    def update_weights_from_sliders(self):
        """从滑动条更新权重 - 顺序：CO、温度、O2、粉尘、风速"""
        if self.manual_weight_locked:
            return

        total = sum(slider.value() for slider in self.slider_panel.sliders.values())
        if total > 0:
            indicators = ['CO', '温度', 'O₂', '风速', '粉尘']
            self.current_weights = [self.slider_panel.sliders[ind].value() / total for ind in indicators]
            self.data_reader.current_weight_mode = "手动滑动条调整"
            self.data_reader.weight_change_reason = "用户手动调整权重"
            self.update_weights_display()

    def set_custom_weights(self, weights):
        """设置自定义权重"""
        if not self.manual_weight_locked:
            self.current_weights = weights
            self.weight_mode = "custom"
            self.data_reader.current_weight_mode = "专业权重配置"
            self.data_reader.weight_change_reason = "专业编辑器设置"
            self.update_weights_display()

    # ==================== 文件投递模式方法 ====================

    def on_file_input_toggled(self, state):
        """启用/禁用文件夹轮询"""
        enabled = state == Qt.Checked
        self.file_input_enabled = enabled

        if enabled:
            watch_dir = self.file_input_path_input.text().strip()
            archive_dir = self.file_input_archive or None
            if not self.configure_file_input(watch_dir, archive_dir):
                self.file_input_checkbox.blockSignals(True)
                self.file_input_checkbox.setChecked(False)
                self.file_input_checkbox.blockSignals(False)
                self.file_input_enabled = False
                return
            self.update_file_input_status(f"监测中: {watch_dir}", "#2e7d32")
        else:
            self.file_ingestor = None
            self.update_file_input_status("文件夹轮询已停用", "gray")

    def on_file_input_path_changed(self, text: str):
        """监测目录变更"""
        self.file_input_path = text.strip()
        if self.file_input_enabled:
            archive_dir = self.file_input_archive or None
            self.configure_file_input(self.file_input_path, archive_dir)

    def browse_file_input_dir(self):
        """选择轮询目录"""
        directory = QFileDialog.getExistingDirectory(
            self,
            "选择传感器数据文件夹",
            self.file_input_path if self.file_input_path else os.getcwd()
        )
        if directory:
            self.file_input_path_input.setText(directory)
            if not self.file_input_enabled:
                self.update_file_input_status(f"已选择: {directory}", "#2c3e50")

    def configure_file_input(self, watch_dir: str, archive_dir: Optional[str] = None) -> bool:
        """配置文件夹轮询"""
        if not watch_dir:
            self.file_ingestor = None
            self.update_file_input_status("未设置监测目录", "orange")
            return False
        if not os.path.isdir(watch_dir):
            self.file_ingestor = None
            self.update_file_input_status("目录不存在", "#d32f2f")
            return False

        self.file_input_path = watch_dir
        if hasattr(self, "file_input_path_input"):
            self.file_input_path_input.blockSignals(True)
            self.file_input_path_input.setText(watch_dir)
            self.file_input_path_input.blockSignals(False)

        if archive_dir:
            try:
                os.makedirs(archive_dir, exist_ok=True)
            except Exception as exc:
                self.update_file_input_status(f"归档目录创建失败: {exc}", "#d32f2f")
                archive_dir = None

        try:
            self.file_ingestor = FileIngestor(
                watch_dir=watch_dir,
                archive_dir=archive_dir,
                pattern="*.json"
            )
            self.update_file_input_status(f"监测中: {watch_dir}", "#2e7d32")
            return True
        except Exception as exc:
            self.file_ingestor = None
            self.update_file_input_status(f"初始化失败: {exc}", "#d32f2f")
            return False

    def update_file_input_status(self, message: str, color: str = "gray"):
        """更新文件夹轮询状态标签"""
        if hasattr(self, "file_input_status_label"):
            self.file_input_status_label.setText(message)
            self.file_input_status_label.setStyleSheet(
                f"color: {color}; font-size: 11px; font-family: 'Microsoft YaHei';")
            self.file_input_status_label.updateGeometry()

    def update_weights_display(self):
        """更新权重显示 - 顺序：CO、温度、O2、粉尘、风速"""
        indicators = ['CO', '温度', 'O₂', '粉尘', '风速']
        weight_lines = [
            f"当前权重: CO:{self.current_weights[0]:.3f}, 温度:{self.current_weights[1]:.3f}, O₂:{self.current_weights[2]:.3f}",
            f"粉尘:{self.current_weights[3]:.3f}, 风速:{self.current_weights[4]:.3f}",
            f"权重模式: {self.data_reader.current_weight_mode}",
            f"调整原因: {self.data_reader.weight_change_reason}"
        ]
        weight_text = "\n".join(weight_lines)
        self.current_weights_label.setText(weight_text)
    
    def show_mapping_dialog(self):
        """显示5档环境质量评估与风机频率映射详情对话框"""
        dialog = MappingInfoDialog(self)
        dialog.exec_()

    def toggle_simulation(self):
        """切换实时数据模拟状态"""
        if self.simulation_running and not self.simulation_paused:
            self.pause_simulation()
        elif self.simulation_running and self.simulation_paused:
            self.resume_simulation()
        else:
            self.start_simulation()

    def start_simulation(self):
        """开始实时数据模拟"""
        try:
            if not self.simulation_running:
                # 清空历史数据
                self.data_reader.data_history = []
                self.data_reader.simulation_data = []
                self.simulation_start_time = datetime.now()

                # 保存当前权重配置（模拟运行中权重将保持不变）
                # 记录启动时使用的权重模式
                if self.weight_mode == "preset":
                    self.data_reader.current_weight_mode = self.preset_combo.currentText()
                elif self.weight_mode == "slider":
                    self.data_reader.current_weight_mode = "手动滑动条调整"
                elif self.weight_mode == "custom":
                    self.data_reader.current_weight_mode = "专业权重配置"
                else:
                    self.data_reader.current_weight_mode = "标准模式"

                # 设置权重变更说明
                self.data_reader.weight_change_reason = "模拟启动时的设定值（运行中保持不变）"

            self.simulation_running = True
            self.simulation_paused = False
            self.simulation_index = 0
            self.simulation_timer.start(1000)  # 1秒更新一次

            self.set_weight_controls_enabled(False)
            self.set_sensor_mode(False)

            self.start_simulation_btn.setText("暂停模拟")
            self.stop_simulation_btn.setEnabled(True)
            self.save_simulation_btn.setEnabled(True)
            self.data_info_label.setText(f"完整过程模拟运行中 - 使用权重模式: {self.data_reader.current_weight_mode}")

            self.right_tabs.setCurrentIndex(1)  # 自动切换到可视化页面
        except Exception as e:
            QMessageBox.critical(self, "错误", f"启动模拟失败: {str(e)}")
            import traceback
            traceback.print_exc()

    def pause_simulation(self):
        """暂停实时数据模拟"""
        self.simulation_paused = True
        self.simulation_timer.stop()

        self.start_simulation_btn.setText("继续模拟")
        self.data_info_label.setText("实时数据模拟已暂停 - 点击继续模拟")

    def resume_simulation(self):
        """继续实时数据模拟"""
        self.simulation_paused = False
        self.simulation_timer.start(2000)

        self.start_simulation_btn.setText("暂停模拟")
        self.data_info_label.setText("实时数据模拟运行中 - 权重自动调整")

    def stop_simulation(self):
        """停止实时数据模拟"""
        self.simulation_running = False
        self.simulation_paused = False
        self.simulation_timer.stop()

        self.set_weight_controls_enabled(True)

        self.start_simulation_btn.setText("开始完整过程模拟")
        self.stop_simulation_btn.setEnabled(False)
        self.data_info_label.setText("模拟已停止 - 可重新开始或手动调整权重")

    # ==================== ✅ 实际系统启停方法 ====================
    
    def start_system(self):
        """启动实时控制系统"""
        try:
            # 1. 连接传感器
            self.data_info_label.setText("正在连接传感器...")
            QApplication.processEvents()  # 更新UI
            
            if self.file_input_enabled:
                watch_dir = self.file_input_path_input.text().strip()
                if not self.configure_file_input(watch_dir, self.file_input_archive or None):
                    QMessageBox.warning(
                        self,
                        "文件夹轮询未就绪",
                        "请先选择有效的数据文件夹，或关闭文件投递模式后重试。"
                    )
                    self.data_info_label.setText("文件夹轮询目录无效，系统未启动")
                    self.data_info_label.setStyleSheet("color: red;")
                    return
                self.sensor_connected = False
                self.sensor_status_label.setText("传感器: 文件夹轮询模式")
                self.sensor_status_label.setStyleSheet("color: #3498db; font-weight: bold;")
            else:
                if not self.sensor_comm.connect():
                    QMessageBox.critical(self, "连接失败", 
                        "传感器连接失败！\n\n"
                        "请检查：\n"
                        "1. 串口号配置是否正确（当前: " + self.sensor_comm.port + "）\n"
                        "2. 传感器是否上电\n"
                        "3. RS485通信线是否连接正确\n"
                        "4. 波特率是否匹配（当前: " + str(self.sensor_comm.baudrate) + "）"
                    )
                    return
                self.sensor_connected = True
                self.sensor_status_label.setText("传感器: ✓ 已连接")
                self.sensor_status_label.setStyleSheet("color: green; font-weight: bold;")
            
            # 2. 连接PLC
            self.data_info_label.setText("正在连接PLC...")
            QApplication.processEvents()
            
            if not self.plc_comm.connect():
                if not self.file_input_enabled:
                    QMessageBox.critical(self, "连接失败", 
                        "PLC连接失败！\n\n"
                        "请检查：\n"
                        "1. PLC IP地址是否正确（当前: " + self.plc_comm.host + "）\n"
                        "2. 网络是否连通\n"
                        "3. PLC是否运行\n"
                        "4. Modbus TCP端口是否正确（当前: " + str(self.plc_comm.port) + "）"
                    )
                    self.sensor_comm.disconnect()
                    self.sensor_connected = False
                    self.sensor_status_label.setText("传感器: 未连接")
                    self.sensor_status_label.setStyleSheet("color: gray; font-weight: bold;")
                    return
                else:
                    self.plc_connected = False
                    self.plc_status_label.setText("PLC: 未连接（文件模式）")
                    self.plc_status_label.setStyleSheet("color: #ff9800; font-weight: bold;")
            else:
                self.plc_connected = True
                self.plc_status_label.setText("PLC: ✓ 已连接")
                self.plc_status_label.setStyleSheet("color: green; font-weight: bold;")
            
            # 3. 清空历史数据
            self.data_reader.data_history = []
            
            # 4. 重置系统启动时间
            self.system_start_time = datetime.now()
            
            # 5. 启动实时数据更新定时器
            self.system_running = True
            self.realtime_timer.start(1000)  # 1秒更新一次
            
            # 6. 更新UI状态
            if hasattr(self, 'start_system_btn'):
                self.start_system_btn.setText("■ 停止系统")
                self.start_system_btn.setStyleSheet(
                    "background-color: #e74c3c; color: white; "
                    "font-size: 14px; padding: 12px; font-weight: bold;"
                )
            
            self.set_weight_controls_enabled(False)
            
            # ✅ 禁用里程段选择（系统运行时不允许更改里程段）
            if hasattr(self, 'mileage_combo'):
                self.mileage_combo.setEnabled(False)
                self.mileage_combo.setStyleSheet("color: gray; background-color: #e0e0e0;")
            
            self.data_info_label.setText("✓ 系统已启动")
            self.data_info_label.setStyleSheet("color: green;")
            
            # 6. 更新连接状态显示
            if hasattr(self, 'connection_status_label'):
                self.connection_status_label.setText("传感器: 已连接 | PLC: 已连接")
                self.connection_status_label.setStyleSheet("color: green;")
            
            QMessageBox.information(self, "系统启动", 
                "✓ 智能通风控制系统已成功启动！\n\n"
                "系统将每秒读取传感器数据并自动控制风机。\n"
                "请确保现场人员已做好准备。"
            )
            
        except Exception as e:
            QMessageBox.critical(self, "启动失败", f"系统启动失败:\n{str(e)}")
            self.stop_system()

    def stop_system(self):
        """停止实时控制系统"""
        try:
            # 1. 停止定时器
            self.realtime_timer.stop()
            self.system_running = False
            
            # 停止自动保存（但不清除设置）
            if self.auto_save_enabled:
                self.auto_save_timer.stop()
            
            # 2. 断开连接
            if self.sensor_connected:
                self.sensor_comm.disconnect()
                self.sensor_connected = False
            
            if self.plc_connected:
                self.plc_comm.disconnect()
                self.plc_connected = False
            
            # 3. 更新UI状态
            if hasattr(self, 'start_system_btn'):
                self.start_system_btn.setText("▶ 启动系统")
                self.start_system_btn.setStyleSheet(
                    "background-color: #27ae60; color: white; "
                    "font-size: 14px; padding: 12px; font-weight: bold;"
                )
            
            self.set_weight_controls_enabled(True)
            
            # ✅ 重新启用里程段选择（系统停止后允许调整里程段）
            if hasattr(self, 'mileage_combo'):
                self.mileage_combo.setEnabled(True)
                self.mileage_combo.setStyleSheet("font-size: 12px; padding: 3px;")
            
            self.data_info_label.setText("系统已停止")
            self.data_info_label.setStyleSheet("color: gray;")
            
            # 4. 更新连接状态显示
            if hasattr(self, 'sensor_status_label'):
                self.sensor_status_label.setText("传感器: 未连接")
                self.sensor_status_label.setStyleSheet("color: gray; font-weight: bold;")
            
            if hasattr(self, 'plc_status_label'):
                self.plc_status_label.setText("PLC: 未连接")
                self.plc_status_label.setStyleSheet("color: gray; font-weight: bold;")
            
            print("系统已安全停止")
            
        except Exception as e:
            print(f"停止系统时出错: {str(e)}")

    def toggle_system(self):
        """切换系统运行状态"""
        if self.system_running:
            # 确认停止
            reply = QMessageBox.question(
                self, "确认停止",
                "确定要停止系统吗？\n这将断开传感器和PLC连接。",
                QMessageBox.Yes | QMessageBox.No,
                QMessageBox.No
            )
            if reply == QMessageBox.Yes:
                self.stop_system()
        else:
            self.start_system()

    def emergency_shutdown(self):
        """紧急停机"""
        reply = QMessageBox.warning(
            self, "⚠ 紧急停机确认",
            "确定要执行紧急停机吗？\n\n"
            "这将：\n"
            "1. 立即发送停止指令到PLC\n"
            "2. 停止所有风机运行\n"
            "3. 断开系统连接\n\n"
            "⚠ 此操作不可撤销！",
            QMessageBox.Yes | QMessageBox.No,
            QMessageBox.No
        )
        
        if reply == QMessageBox.Yes:
            try:
                # 发送紧急停止指令到PLC
                if self.plc_connected:
                    self.plc_comm.emergency_stop()
                
                # 停止系统
                self.stop_system()
                
                QMessageBox.critical(self, "⚠ 紧急停机", 
                    "已执行紧急停机！\n\n"
                    "所有风机已停止。\n"
                    "请检查现场情况后再重新启动。"
                )
            except Exception as e:
                QMessageBox.critical(self, "错误", f"紧急停机执行失败:\n{str(e)}")
    
    def load_system_config(self, config_path='config/system_config.json'):
        """加载系统配置文件"""
        if not os.path.exists(config_path):
            print(f"配置文件不存在: {config_path}，使用默认配置")
            return False
        
        try:
            with open(config_path, 'r', encoding='utf-8') as f:
                config = json.load(f)
            
            # 应用传感器配置
            sensor_config = config.get('sensor', {})
            self.sensor_comm = SensorCommunication(
                port=sensor_config.get('port', 'COM1'),
                baudrate=sensor_config.get('baudrate', 9600)
            )
            
            # 应用PLC配置
            plc_config = config.get('plc', {})
            self.plc_comm = PLCCommunication(
                mode=plc_config.get('mode', 'tcp'),
                host=plc_config.get('host', '192.168.1.100'),
                port=plc_config.get('port', 502)
            )
            # 文件投递配置
            file_input = config.get('file_input', {})
            self.file_input_enabled = bool(file_input.get('enabled', False))
            self.file_input_path = file_input.get('watch_dir', '')
            self.file_input_archive = file_input.get('archive_dir', '')
            pattern = file_input.get('pattern', '*.json')
            if self.file_input_enabled and self.file_input_path:
                try:
                    self.file_ingestor = FileIngestor(
                        watch_dir=self.file_input_path,
                        archive_dir=self.file_input_archive or None,
                        pattern=pattern
                    )
                except Exception as exc:
                    print(f"✗ 文件投递模式初始化失败: {exc}")
                    self.file_ingestor = None
                    self.file_input_enabled = False
            
            # 应用控制配置
            control_config = config.get('control', {})
            self.current_weights = control_config.get('weights', [0.484, 0.229, 0.147, 0.045, 0.095])
            
            # 应用自动保存配置
            auto_save_config = config.get('auto_save', {})
            saved_path = auto_save_config.get('save_path', '')
            if saved_path and os.path.exists(saved_path):
                self.auto_save_path = saved_path
                if hasattr(self, 'save_path_input'):
                    self.save_path_input.setText(saved_path)
            
            saved_interval = auto_save_config.get('interval', 60)
            if hasattr(self, 'save_interval_spinbox'):
                self.save_interval_spinbox.setValue(saved_interval)
            
            print("✓ 系统配置加载成功")
            return True
            
        except Exception as e:
            print(f"✗ 配置文件加载失败: {str(e)}")
            return False
    
    def open_communication_config(self):
        """打开通信配置对话框"""
        dialog = CommunicationConfigDialog(self)
        if dialog.exec_():
            # 配置已更新，重新创建通信对象
            QMessageBox.information(self, "配置更新", 
                "通信配置已更新！\n下次启动系统时将使用新配置。")
    
    def save_history_data(self):
        """保存历史数据到CSV文件"""
        if not self.data_reader.data_history:
            QMessageBox.warning(self, "无数据", "当前没有可保存的历史数据")
            return
        
        try:
            file_path, _ = QFileDialog.getSaveFileName(
                self, "保存历史数据", 
                f"system_data_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv",
                "CSV文件 (*.csv)"
            )
            
            if file_path:
                # 构建数据记录
                records = []
                for item in self.data_reader.data_history:
                    record = {
                        'timestamp': item.timestamp.strftime('%Y-%m-%d %H:%M:%S') if hasattr(item, 'timestamp') else '',
                    }
                    
                    # 添加6个传感器的数据
                    for sensor_id in ['Q11', 'Q12', 'Q21', 'Q22', 'Q31', 'Q32']:
                        sensor_data = item.sensor_data.get(sensor_id, {})
                        record[f'{sensor_id}_CO'] = sensor_data.get('CO', 0)
                        record[f'{sensor_id}_O2'] = sensor_data.get('O2', 0)
                        record[f'{sensor_id}_dust'] = sensor_data.get('dust', 0)
                        record[f'{sensor_id}_wind'] = sensor_data.get('wind', 0)
                        record[f'{sensor_id}_temp'] = sensor_data.get('temp', 0)
                    
                    # 添加控制信息
                    if hasattr(item, 'extra_data'):
                        record['sub_fan_freq'] = item.extra_data.get('sub_fan_freq', 0)
                        record['main_fan_freq'] = item.extra_data.get('main_fan_freq', 0)
                        record['env_level'] = item.extra_data.get('env_level', 0)
                    
                    record['min_score'] = item.min_score if hasattr(item, 'min_score') else 0
                    record['controlling_sensor'] = item.controlling_sensor if hasattr(item, 'controlling_sensor') else ''
                    
                    records.append(record)
                
                # 保存为CSV
                df = pd.DataFrame(records)
                df.to_csv(file_path, index=False, encoding='utf-8-sig')
                
                QMessageBox.information(self, "保存成功", 
                    f"成功保存 {len(self.data_reader.data_history)} 条历史数据到:\n{file_path}")
        
        except Exception as e:
            QMessageBox.warning(self, "保存失败", f"保存历史数据失败: {str(e)}")
    
    # ==================== 自动保存功能方法 ====================
    
    def on_auto_save_toggled(self, state):
        """自动保存开关切换"""
        if state == Qt.Checked:
            # 检查是否设置了保存路径
            if not self.auto_save_path:
                QMessageBox.warning(self, "未设置路径", 
                    "请先选择数据保存路径！")
                self.auto_save_checkbox.setChecked(False)
                return
            
            # 检查路径是否存在
            if not os.path.exists(self.auto_save_path):
                try:
                    os.makedirs(self.auto_save_path, exist_ok=True)
                except Exception as e:
                    QMessageBox.critical(self, "路径错误", 
                        f"无法创建保存路径:\n{str(e)}")
                    self.auto_save_checkbox.setChecked(False)
                    return
            
            # 启用自动保存
            self.auto_save_enabled = True
            interval = self.save_interval_spinbox.value() * 1000  # 转换为毫秒
            self.auto_save_timer.start(interval)
            self.auto_save_count = 0
            self.last_auto_save_time = datetime.now()
            
            self.auto_save_status_label.setText(
                f"✓ 已启用 | 间隔: {self.save_interval_spinbox.value()}秒"
            )
            self.auto_save_status_label.setStyleSheet("color: green; font-size: 11px;")
            
            print(f"✓ 自动保存已启用，路径: {self.auto_save_path}")
        else:
            # 停止自动保存
            self.auto_save_enabled = False
            self.auto_save_timer.stop()
            
            self.auto_save_status_label.setText(
                f"已停止 | 共保存{self.auto_save_count}次"
            )
            self.auto_save_status_label.setStyleSheet("color: gray; font-size: 11px;")
            
            print("✓ 自动保存已停止")
    
    def browse_save_path(self):
        """浏览选择保存路径"""
        directory = QFileDialog.getExistingDirectory(
            self, "选择数据保存目录", 
            self.auto_save_path if self.auto_save_path else os.getcwd()
        )
        
        if directory:
            self.auto_save_path = directory
            self.save_path_input.setText(directory)
            print(f"✓ 保存路径已设置: {directory}")
            
            # 保存到配置文件
            try:
                config_path = 'config/system_config.json'
                if os.path.exists(config_path):
                    with open(config_path, 'r', encoding='utf-8') as f:
                        config = json.load(f)
                else:
                    config = {}
                
                if 'auto_save' not in config:
                    config['auto_save'] = {}
                
                config['auto_save']['save_path'] = directory
                config['auto_save']['interval'] = self.save_interval_spinbox.value()
                
                os.makedirs('config', exist_ok=True)
                with open(config_path, 'w', encoding='utf-8') as f:
                    json.dump(config, f, indent=4, ensure_ascii=False)
                
                print(f"✓ 保存路径已保存到配置文件")
            except Exception as e:
                print(f"⚠ 保存配置文件失败: {str(e)}")
    
    def auto_save_data(self):
        """自动保存传感器数据"""
        if not self.auto_save_enabled or not self.data_reader.data_history:
            return
        
        try:
            # 生成文件名（带时间戳）
            timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            filename = f"sensor_data_{timestamp}.csv"
            file_path = os.path.join(self.auto_save_path, filename)
            
            # 构建数据记录
            records = []
            for item in self.data_reader.data_history:
                record = {
                    'timestamp': item.timestamp.strftime('%Y-%m-%d %H:%M:%S') if hasattr(item, 'timestamp') else '',
                }
                
                # 添加6个传感器的数据（5个参数：CO、O2、温度、风速、粉尘）
                for sensor_id in ['Q11', 'Q12', 'Q21', 'Q22', 'Q31', 'Q32']:
                    sensor_data = item.sensor_data.get(sensor_id, {})
                    record[f'{sensor_id}_CO'] = sensor_data.get('CO', 0)
                    record[f'{sensor_id}_O2'] = sensor_data.get('O2', 0)
                    record[f'{sensor_id}_temp'] = sensor_data.get('temp', 0)
                    record[f'{sensor_id}_wind'] = sensor_data.get('wind', 0)
                    record[f'{sensor_id}_dust'] = sensor_data.get('dust', 0)
                
                # 添加控制信息
                if hasattr(item, 'extra_data'):
                    record['sub_fan_freq'] = item.extra_data.get('sub_fan_freq', 0)
                    record['main_fan_freq'] = item.extra_data.get('main_fan_freq', 0)
                    record['env_level'] = item.extra_data.get('env_level', 0)
                    record['pressure_sensor_1'] = item.extra_data.get('pressure_sensor_1', 0)
                    record['pressure_sensor_2'] = item.extra_data.get('pressure_sensor_2', 0)
                
                record['min_score'] = item.min_score if hasattr(item, 'min_score') else 0
                record['controlling_sensor'] = item.controlling_sensor if hasattr(item, 'controlling_sensor') else ''
                
                # 添加功耗信息
                if hasattr(item, 'total_power'):
                    record['total_power'] = item.total_power
                    record['main_power'] = item.main_power
                    record['sub_power'] = item.sub_power
                
                records.append(record)
            
            # 保存为CSV
            df = pd.DataFrame(records)
            df.to_csv(file_path, index=False, encoding='utf-8-sig')
            
            # 更新计数和状态
            self.auto_save_count += 1
            self.last_auto_save_time = datetime.now()
            
            # 更新状态显示
            self.auto_save_status_label.setText(
                f"✓ 已保存 {self.auto_save_count} 次 | "
                f"最后保存: {self.last_auto_save_time.strftime('%H:%M:%S')}"
            )
            self.auto_save_status_label.setStyleSheet("color: green; font-size: 11px;")
            
            print(f"✓ 自动保存成功: {filename} ({len(records)}条记录)")
            
        except Exception as e:
            print(f"✗ 自动保存失败: {str(e)}")
            self.auto_save_status_label.setText(f"✗ 保存失败: {str(e)[:30]}")
            self.auto_save_status_label.setStyleSheet("color: red; font-size: 11px;")

    def open_professional_editor(self):
        """打开专业权重编辑器"""
        if self.manual_weight_locked:
            QMessageBox.information(self, "提示", "当前处于模拟模式，权重自动调整中，无法手动修改")
            return
        dialog = ProfessionalWeightConfig(self)
        dialog.exec_()

    def on_visualization_tab_changed(self, index):
        """当切换到可视化标签页时，确保图表更新"""
        if index == 1:
            self.data_viz_widget.update_chart(self.data_reader.data_history)

    def on_mode_changed(self, mode_text):
        """运行模式改变回调"""
        if mode_text == '环保模式':
            self.current_mode = 'environmental'
        else:
            self.current_mode = 'energy_saving'

        # 更新环境标准
        if self.data_reader.current_multi_data and self.data_reader.current_multi_data.sensor_data:
            control_result = self.get_fan_control_by_min_score(self.data_reader.current_multi_data)
            self.update_control_decision_display(control_result)

        print(f"运行模式已切换至: {mode_text}")

    def on_control_mode_changed(self, control_mode_text):
        """控制模式改变回调"""
        if control_mode_text == '自动':
            self.control_mode = 'auto'
        else:
            self.control_mode = 'manual'

        # 根据权限检查是否可以切换
        if not self.check_permission('manual_auto_switch'):
            QMessageBox.warning(self, "权限不足", f"当前权限级别({self.permission_level})不允许切换控制模式")
            if control_mode_text == '手动':
                self.control_mode_combo.setCurrentText('自动')
                self.control_mode = 'auto'
            return

        print(f"控制模式已切换至: {control_mode_text}")

    def on_permission_changed(self, permission_text):
        """权限级别改变回调"""
        permission_map = {
            '高级权限': 'advanced',
            '中级权限': 'intermediate',
            '低级权限': 'basic'
        }
        self.permission_level = permission_map.get(permission_text, 'advanced')
        print(f"权限级别已切换至: {permission_text}")

        # 根据权限禁用/启用功能
        self.update_ui_by_permission()

    def on_mileage_changed(self, index):
        """掘进里程段改变回调"""
        self.update_mileage_info_display()

    def update_mileage_info_display(self):
        """更新掘进里程信息显示"""
        if not hasattr(self, 'mileage_combo'):
            return
        
        # 里程段映射
        mileage_map = {
            0: ('0-300m', '初期', 150),
            1: ('300-800m', '前期', 550),
            2: ('800-1300m', '中期', 1050),
            3: ('1300-1800m', '后期', 1550),
            4: ('1800-2100m', '末期', 1950)
        }
        
        index = self.mileage_combo.currentIndex()
        mileage_key, stage, representative_mileage = mileage_map[index]
        
        # 获取对应参数
        load_factor = MILEAGE_LOAD_CONFIG[mileage_key]
        base_freq = BASE_FREQUENCY_CONFIG[mileage_key]
        
        # 构建显示文本
        info_html = f"""
        <div style='padding: 8px; line-height: 2.0; font-family: "Microsoft YaHei";'>
            <div style='margin-bottom: 8px;'>
                <span style='font-size: 13px; color: #333;'>里程段：</span>
                <span style='font-size: 14px; font-weight: bold; color: #000;'>{mileage_key}</span>
            </div>
            <div style='margin-bottom: 8px;'>
                <span style='font-size: 13px; color: #333;'>施工阶段：</span>
                <span style='font-size: 13px; color: #000;'>{stage}</span>
            </div>
            <div style='margin-bottom: 8px;'>
                <span style='font-size: 13px; color: #333;'>基础频率：</span>
                <span style='font-size: 14px; font-weight: bold; color: #000;'>{base_freq} Hz</span>
            </div>
            <div>
                <span style='font-size: 13px; color: #333;'>负荷率：</span>
                <span style='font-size: 13px; color: #000;'>{load_factor*100:.0f}%</span>
            </div>
        </div>
        """
        
        self.mileage_info_label.setText(info_html)
    
    def get_current_mileage_key(self):
        """
        获取当前选择的里程段键值（用于控制算法）
        从 mileage_combo 下拉框获取用户选择的里程段
        
        返回: 里程段字符串，如 '0-300m', '300-800m' 等
        """
        if not hasattr(self, 'mileage_combo'):
            return '800-1300m'  # 默认中期
        
        # 里程段映射：ComboBox索引 -> 里程段键值
        mileage_map = {
            0: '0-300m',
            1: '300-800m',
            2: '800-1300m',
            3: '1300-1800m',
            4: '1800-2100m'
        }
        
        index = self.mileage_combo.currentIndex()
        return mileage_map.get(index, '800-1300m')  # 默认返回中期

    def check_permission(self, feature):
        """检查是否有权限执行指定功能"""
        if self.permission_level in PERMISSION_FEATURES:
            return feature in PERMISSION_FEATURES[self.permission_level]
        return False

    def update_ui_by_permission(self):
        """根据权限更新UI状态"""
        # 根据权限级别启用/禁用控件
        can_mode_switch = self.check_permission('mode_switch')
        can_manual_auto = self.check_permission('manual_auto_switch')

        # 更新控件状态（这里可以根据权限禁用/启用）
        pass

    def apply_styles(self):
        """应用工业风格样式"""
        self.setStyleSheet("""
            QMainWindow {
                background-color: #f5f5f5;
                font-family: "Microsoft YaHei", Arial;
            }
            QGroupBox {
                font-weight: bold;
                border: 2px solid #cccccc;
                border-radius: 5px;
                margin-top: 1ex;
                padding-top: 10px;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 5px 0 5px;
                color: #2c3e50;
            }
            QPushButton {
                background-color: #3498db;
                color: white;
                border: none;
                padding: 8px 15px;
                border-radius: 4px;
                font-weight: bold;
            }
            QPushButton:hover {
                background-color: #2980b9;
            }
            QPushButton:pressed {
                background-color: #21618c;
            }
            QPushButton:disabled {
                background-color: #bdc3c7;
                color: #7f8c8d;
            }
            QTabWidget::pane {
                border: 1px solid #cccccc;
                background-color: white;
            }
            QTabBar::tab {
                background-color: #ecf0f1;
                padding: 8px 15px;
                margin-right: 2px;
                border-top-left-radius: 4px;
                border-top-right-radius: 4px;
            }
            QTabBar::tab:selected {
                background-color: #3498db;
                color: white;
            }
            QProgressBar {
                border: 2px solid grey;
                border-radius: 5px;
                text-align: center;
                font-weight: bold;
            }
            QProgressBar::chunk {
                background-color: qlineargradient(x1:0, y1:0, x2:1, y2:0,
                    stop:0 #e74c3c, stop:0.3 #f39c12, stop:0.7 #2ecc71, stop:1 #27ae60);
            }
        """)


# 其余辅助类保持不变...
class MultiSensorVisualizationWidget(QWidget):
    """多传感器数据可视化组件"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.data_history = []
        self.power_figure = None
        self.power_canvas = None
        self.init_ui()

    def init_ui(self):
        """初始化用户界面"""
        layout = QVBoxLayout(self)

        # 传感器数据图表（优化尺寸）
        self.figure = Figure(figsize=(10, 8), dpi=100, layout='constrained')
        self.canvas = FigureCanvas(self.figure)
        self.canvas.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

        # 功耗图表
        self.power_figure = Figure(figsize=(10, 2.5), dpi=100, layout='constrained')
        self.power_canvas = FigureCanvas(self.power_figure)
        self.power_canvas.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

        layout.addWidget(self.canvas)
        layout.addWidget(self.power_canvas)

    def update_chart(self, data_history):
        """更新图表显示 - 按传感器分板块，每个传感器显示参数曲线"""
        if not data_history:
            self.figure.clear()
            ax = self.figure.add_subplot(111)
            ax.text(0.5, 0.5, '无可用数据\n请开始模拟观察完整控制过程',
                    horizontalalignment='center', verticalalignment='center',
                    transform=ax.transAxes, fontsize=14)
            ax.set_xticks([])
            ax.set_yticks([])
            self.canvas.draw()
            return

        self.figure.clear()
        try:
            timestamps = [item.timestamp for item in data_history]

            # 提取所有传感器的所有参数数据（不包含环境得分Q）
            all_sensor_data = {}
            
            for sensor_id in SENSOR_NETWORK.keys():
                all_sensor_data[sensor_id] = {
                    'CO': [], 'O2': [], 'dust': [], 'wind': [], 'temp': []
                }

            for item in data_history:
                for sensor_id, data in item.sensor_data.items():
                    all_sensor_data[sensor_id]['CO'].append(data['CO'])
                    all_sensor_data[sensor_id]['O2'].append(data['O2'])
                    all_sensor_data[sensor_id]['dust'].append(data['dust'])
                    all_sensor_data[sensor_id]['wind'].append(data['wind'])
                    all_sensor_data[sensor_id]['temp'].append(data['temp'])

            # 创建子图：6个传感器，每个显示参数曲线
            # 使用3行2列布局，每个传感器一个子图
            fig = self.figure
            time_format = mdates.DateFormatter('%H:%M:%S')

            # 参数配置（名称、颜色、标准线）- 按权重顺序：CO、温度、O2、粉尘、风速
            param_configs = {
                'CO': {'label': 'CO (mg/m3)', 'color': 'red', 'standard': 15, 'std_label': '标准15'},
                'temp': {'label': '温度 (℃)', 'color': 'orange', 'standard': 25, 'std_label': '标准25'},
                'O2': {'label': 'O2 (%)', 'color': 'green', 'standard': 20, 'std_label': '标准20'},
                'wind': {'label': '风速 (m/s)', 'color': 'deepskyblue', 'standard': 0.5, 'std_label': '标准0.5'},
                'dust': {'label': '粉尘 (mg/m3)', 'color': 'brown', 'standard': 2, 'std_label': '标准2'}
            }

            # 为每个传感器创建一个子图
            sensor_ids = sorted(SENSOR_NETWORK.keys())
            for idx, sensor_id in enumerate(sensor_ids):
                ax = fig.add_subplot(3, 2, idx + 1)
                
                # 为该传感器绘制6个参数曲线
                for param, config in param_configs.items():
                    data_values = all_sensor_data[sensor_id][param]
                    ax.plot(timestamps, data_values, 
                           color=config['color'], 
                           linewidth=1.5, 
                           label=config['label'], 
                           alpha=0.7)
                    
                    # 添加标准线
                    if config['standard'] is not None:
                        ax.axhline(y=config['standard'], 
                                  color=config['color'], 
                                  linestyle='--', 
                                  alpha=0.3, 
                                  linewidth=1)
                
                # 设置标题和标签
                location = SENSOR_NETWORK[sensor_id]['location']
                ax.set_title(f'{sensor_id} - {location}', fontsize=10, fontweight='bold')
                ax.set_ylabel('数值', fontsize=9)
                ax.grid(True, linestyle='--', alpha=0.3)
                ax.xaxis.set_major_formatter(time_format)
                # 固定图例位置在右上角，防止位置变动
                ax.legend(loc='upper right', fontsize=7, ncol=2, framealpha=0.8)
                
                # 旋转x轴标签
                plt.setp(ax.xaxis.get_majorticklabels(), rotation=45, ha='right', fontsize=7)

            with warnings.catch_warnings():
                warnings.filterwarnings("ignore", message=".*figure layout has changed to tight.*")
                warnings.filterwarnings("ignore", message=".*Glyph.*missing from current font.*")
                self.figure.tight_layout()
            self.canvas.draw()

        except Exception as e:
            print(f"图表更新错误: {e}")
            import traceback
            traceback.print_exc()
            self.figure.clear()
            ax = self.figure.add_subplot(111)
            ax.text(0.5, 0.5, f'图表错误: {str(e)}',
                    horizontalalignment='center', verticalalignment='center',
                    transform=ax.transAxes, fontsize=12, color='red')
            ax.set_xticks([])
            ax.set_yticks([])
            self.canvas.draw()

    def update_power_chart(self, data_history):
        """更新风机频率变化曲线图表"""
        if not self.power_figure or not self.power_canvas:
            return

        if not data_history:
            self.power_figure.clear()
            ax = self.power_figure.add_subplot(111)
            ax.text(0.5, 0.5, '无频率数据',
                    horizontalalignment='center', verticalalignment='center',
                    transform=ax.transAxes, fontsize=12)
            ax.set_xticks([])
            ax.set_yticks([])
            self.power_canvas.draw()
            return

        try:
            # 从历史数据中提取频率信息
            timestamps = [item.timestamp for item in data_history]
            
            # 提取主风机和子风机频率数据
            main_fan_freqs = []
            sub_fan_freqs = []
            calculated_freqs = []  # 计算出的目标频率
            env_levels = []  # 环境等级
            
            for item in data_history:
                # 从额外数据中获取频率
                main_fan_freqs.append(item.extra_data.get('main_fan_freq', 0))
                sub_fan_freqs.append(item.extra_data.get('sub_fan_freq', 0))
                calculated_freqs.append(item.extra_data.get('calculated_sub_freq', 0))
                env_levels.append(item.extra_data.get('env_level', 1))
            self.power_figure.clear()
            ax = self.power_figure.add_subplot(111)

            # 绘制频率变化曲线
            ax.plot(timestamps, sub_fan_freqs, 'b-', label='子风机实际频率', linewidth=2, marker='o', markersize=3)
            ax.plot(timestamps, calculated_freqs, 'r--', label='计算目标频率', linewidth=1.5, alpha=0.7)
            ax.plot(timestamps, main_fan_freqs, 'g-', label='主风机频率', linewidth=2, alpha=0.8)
            
            # 添加3Hz死区参考线
            if len(sub_fan_freqs) > 0:
                ax.axhline(y=sub_fan_freqs[0] + 3, color='orange', linestyle=':', alpha=0.5, linewidth=1, label='±3Hz死区')
                ax.axhline(y=sub_fan_freqs[0] - 3, color='orange', linestyle=':', alpha=0.5, linewidth=1)

            ax.set_xlabel('时间', fontsize=10)
            ax.set_ylabel('频率 (Hz)', fontsize=10)
            ax.set_title('风机频率变化曲线（含3Hz死区缓冲）', fontsize=12, fontweight='bold')
            ax.grid(True, linestyle='--', alpha=0.5)
            ax.legend(loc='upper left', fontsize=9)
            ax.set_ylim(0, 55)  # 频率范围0-55Hz

            # 格式化时间轴
            time_format = mdates.DateFormatter('%H:%M:%S')
            ax.xaxis.set_major_formatter(time_format)
            plt.setp(ax.xaxis.get_majorticklabels(), rotation=45, fontsize=8)

            with warnings.catch_warnings():
                warnings.filterwarnings("ignore", message=".*figure layout has changed to tight.*")
                self.power_figure.tight_layout()

            self.power_canvas.draw()

        except Exception as e:
            print(f"频率图表更新错误: {e}")
            import traceback
            traceback.print_exc()
            self.power_figure.clear()
            ax = self.power_figure.add_subplot(111)
            ax.text(0.5, 0.5, f'频率图表错误: {str(e)}',
                    horizontalalignment='center', verticalalignment='center',
                    transform=ax.transAxes, fontsize=10, color='red')
            ax.set_xticks([])
            ax.set_yticks([])
            self.power_canvas.draw()


class WeightAdjustmentPanel(QWidget):
    """权重调节面板 - 滑动条方式"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.parent = parent
        self.sliders = {}
        self.labels = {}
        self.updating = False
        self.init_ui()

    def init_ui(self):
        """初始化用户界面"""
        grid = QGridLayout()
        grid.setHorizontalSpacing(8)
        grid.setVerticalSpacing(6)
        grid.setContentsMargins(4, 4, 4, 4)
        # 指标顺序：CO、温度、O2、粉尘、风速（与权重顺序一致）
        indicators = ['CO', '温度', 'O₂', '粉尘', '风速']
        default_weights = [0.484, 0.229, 0.147, 0.045, 0.095]  # AHP权重
        # 面板字体统一为较小字号，避免挤压
        self.setStyleSheet("QLabel { font-family: 'Microsoft YaHei'; font-size: 9pt; }")
        
        for row, (ind, default) in enumerate(zip(indicators, default_weights)):
            name_label = QLabel(ind)
            slider = QSlider(Qt.Horizontal)
            slider.setRange(0, 100)
            slider.setValue(int(round(default * 100)))
            slider.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)
            slider.valueChanged.connect(self.on_weight_changed)

            value_label = QLabel(f"{slider.value()/100:.3f}")
            value_label.setAlignment(Qt.AlignRight)
            value_label.setMinimumWidth(56)

            grid.addWidget(name_label, row, 0)
            grid.addWidget(slider, row, 1)
            grid.addWidget(value_label, row, 2)

            self.sliders[ind] = slider
            self.labels[ind] = value_label

        tip_label = QLabel("提示: 总和恒为1.000，滑块数值与右侧显示百分比一致")
        tip_label.setWordWrap(True)
        tip_label.setStyleSheet("color: gray; font-size: 10px; background-color: #f0f0f0; padding: 4px;")
        grid.addWidget(tip_label, len(indicators), 0, 1, 3)
        self.setLayout(grid)

    def on_weight_changed(self):
        """权重变化时更新显示并调整其他滑块"""
        if self.updating or (self.parent and self.parent.manual_weight_locked):
            return

        self.updating = True
        try:
            # 被操作的滑块
            changed_slider = next((ind for ind, s in self.sliders.items() if s == self.sender()), None)

            if changed_slider is None:
                return

            current_values = {ind: s.value() for ind, s in self.sliders.items()}
            changed_value = self.sliders[changed_slider].value()
            remaining_budget = 100 - changed_value

            others = {ind: v for ind, v in current_values.items() if ind != changed_slider}
            others_sum = sum(others.values())

            new_values = {changed_slider: changed_value}
            if others_sum > 0:
                for ind, v in others.items():
                    new_values[ind] = max(0, int(round(remaining_budget * (v / others_sum))))
            else:
                equal_share = int(round(remaining_budget / max(1, len(others))))
                for ind in others.keys():
                    new_values[ind] = max(0, equal_share)

            diff = 100 - sum(new_values.values())
            if diff != 0:
                order = ['CO', '温度', 'O₂', '粉尘', '风速']
                for ind in order:
                    if ind == changed_slider:
                        continue
                    if ind in new_values:
                        new_values[ind] = max(0, new_values[ind] + (1 if diff > 0 else -1))
                        diff += -1 if diff > 0 else 1
                        if diff == 0:
                            break

            for ind, val in new_values.items():
                self.sliders[ind].setValue(val)
                self.labels[ind].setText(f"{val/100:.3f}")

            if self.parent:
                self.parent.on_weights_changed()
        finally:
            self.updating = False


class ProfessionalWeightConfig(QDialog):
    """专业权重配置对话框"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.parent = parent
        self.setWindowTitle("专业权重配置")
        self.setModal(True)
        self.resize(500, 400)
        self.init_ui()

    def init_ui(self):
        """初始化用户界面"""
        layout = QVBoxLayout()
        self.table = QTableWidget(5, 3)
        self.table.setHorizontalHeaderLabels(["指标", "权重", "说明"])

        # 权重配置（顺序：CO、温度、O2、粉尘、风速）
        data = [
            ["CO浓度", "0.484", "有毒气体，急性中毒风险高，最高优先级"],
            ["温度", "0.229", "作业舒适度指标，高温影响显著"],
            ["O₂浓度", "0.147", "维持呼吸，正常情况较稳定"],
            ["粉尘浓度", "0.045", "长期健康影响"],
            ["通风风速", "0.095", "影响污染物扩散效率"]
        ]

        for i, row_data in enumerate(data):
            for j, value in enumerate(row_data):
                item = QTableWidgetItem(value)
                if j == 1:
                    item.setFlags(item.flags() | Qt.ItemIsEditable)
                self.table.setItem(i, j, item)

        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)

        btn_layout = QHBoxLayout()
        self.normalize_btn = QPushButton("自动归一化")
        self.normalize_btn.clicked.connect(self.normalize_weights)
        self.apply_btn = QPushButton("应用权重")
        self.apply_btn.clicked.connect(self.apply_weights)
        self.cancel_btn = QPushButton("取消")
        self.cancel_btn.clicked.connect(self.reject)

        btn_layout.addWidget(self.normalize_btn)
        btn_layout.addWidget(self.apply_btn)
        btn_layout.addWidget(self.cancel_btn)

        layout.addWidget(QLabel("专业权重配置（可直接编辑权重值）:"))
        layout.addWidget(self.table)
        layout.addLayout(btn_layout)
        self.setLayout(layout)

    def normalize_weights(self):
        """确保权重总和为1.0"""
        total = 0
        weights = []
        for i in range(5):
            try:
                weight = float(self.table.item(i, 1).text())
                weights.append(weight)
                total += weight
            except:
                weights.append(0)

        if total > 0:
            for i in range(5):
                normalized = weights[i] / total
                self.table.item(i, 1).setText(f"{normalized:.3f}")

    def apply_weights(self):
        """应用权重到主窗口"""
        if self.parent and self.parent.manual_weight_locked:
            QMessageBox.information(self, "提示", "当前处于模拟模式，权重自动调整中，无法手动修改")
            return

        if self.parent:
            weights = []
            for i in range(5):
                try:
                    weight = float(self.table.item(i, 1).text())
                    weights.append(weight)
                except:
                    QMessageBox.warning(self, "错误", f"第{i + 1}行权重格式错误!")
                    return

            total = sum(weights)
            if abs(total - 1.0) > 0.001:
                QMessageBox.warning(self, "错误", f"权重总和应为1.0，当前为{total:.3f}!")
                return

            self.parent.set_custom_weights(weights)
            self.accept()


class MappingInfoDialog(QDialog):
    """5档环境质量评估与风机频率映射详情对话框"""
    
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("5档环境质量评估与风机频率映射详情")
        self.setMinimumSize(800, 600)
        self.init_ui()
    
    def init_ui(self):
        """初始化用户界面"""
        layout = QVBoxLayout()
        
        # 创建标签页
        tabs = QTabWidget()
        
        # 第一页：档位分级体系
        gear_tab = QWidget()
        gear_layout = QVBoxLayout(gear_tab)
        
        gear_text = """
<h2 style="color: #2c3e50;">环境质量5档分级体系</h2>
<table border="1" cellpadding="8" cellspacing="0" style="border-collapse: collapse; width: 100%; margin: 10px 0;">
    <tr style="background-color: #3498db; color: white;">
        <th>档位</th>
        <th>Q值范围</th>
        <th>环境等级</th>
        <th>频率倍数区间</th>
        <th>详细描述</th>
    </tr>
    <tr style="background-color: #e74c3c; color: white;">
        <td><b>1</b></td>
        <td>[0.00, 0.30)</td>
        <td><b>劣</b></td>
        <td>0.9-1.0×基频</td>
        <td>环境恶劣，需立即强化通风，可能需要人员撤离</td>
    </tr>
    <tr style="background-color: #f39c12;">
        <td><b>2</b></td>
        <td>[0.30, 0.50)</td>
        <td><b>中下</b></td>
        <td>0.7-0.8×基频</td>
        <td>环境质量较差，需加强通风力度</td>
    </tr>
    <tr style="background-color: #f1c40f;">
        <td><b>3</b></td>
        <td>[0.50, 0.70)</td>
        <td><b>中等</b></td>
        <td>0.5-0.6×基频</td>
        <td>环境质量中等，维持正常通风运行</td>
    </tr>
    <tr style="background-color: #2ecc71;">
        <td><b>4</b></td>
        <td>[0.70, 0.90)</td>
        <td><b>良</b></td>
        <td>0.3-0.4×基频</td>
        <td>环境质量较好，可适度降低通风负荷</td>
    </tr>
    <tr style="background-color: #16a085;">
        <td><b>5</b></td>
        <td>[0.90, 1.00]</td>
        <td><b>优</b></td>
        <td>0.1-0.2×基频</td>
        <td>环境质量优秀，采用节能通风模式</td>
    </tr>
</table>
<p style="color: #7f8c8d; font-style: italic; margin: 10px 0;">
<b>注：</b>5等级体系，系统在区间内随机生成整数频率值
</p>
        """.strip()
        
        gear_label = QLabel(gear_text)
        gear_label.setTextFormat(Qt.RichText)
        gear_label.setWordWrap(True)
        gear_scroll = QTextEdit()
        gear_scroll.setHtml(gear_text)
        gear_scroll.setReadOnly(True)
        gear_layout.addWidget(gear_scroll)
        
        tabs.addTab(gear_tab, "档位分级体系")
        
        # 第二页：掘进里程配置
        mileage_tab = QWidget()
        mileage_layout = QVBoxLayout(mileage_tab)
        
        mileage_text = """
<h2 style="color: #2c3e50;">5段掘进里程基础频率配置</h2>
<table border="1" cellpadding="8" cellspacing="0" style="border-collapse: collapse; width: 100%; margin: 10px 0;">
    <tr style="background-color: #3498db; color: white;">
        <th>里程段</th>
        <th>施工阶段</th>
        <th>满负荷频率</th>
        <th>负荷率</th>
        <th>基础档频率</th>
    </tr>
    <tr>
        <td><b>0-300m</b></td>
        <td>初期</td>
        <td>20 Hz</td>
        <td>40%</td>
        <td>档位1劣: 18-20 Hz</td>
    </tr>
    <tr>
        <td><b>300-800m</b></td>
        <td>前期</td>
        <td>35 Hz</td>
        <td>70%</td>
        <td>档位1劣: 31-35 Hz</td>
    </tr>
    <tr>
        <td><b>800-1300m</b></td>
        <td>中期</td>
        <td>42 Hz</td>
        <td>84%</td>
        <td>档位1劣: 38-42 Hz</td>
    </tr>
    <tr>
        <td><b>1300-1800m</b></td>
        <td>后期</td>
        <td>45 Hz</td>
        <td>90%</td>
        <td>档位1劣: 41-45 Hz</td>
    </tr>
    <tr>
        <td><b>1800-2100m</b></td>
        <td>末期</td>
        <td>50 Hz</td>
        <td>98%</td>
        <td>档位1劣: 45-50 Hz</td>
    </tr>
</table>
<p style="color: #7f8c8d; margin: 10px 0;">
<b>说明：</b>随着掘进里程增加，通风距离加长，需要更高的风机频率以保证掌子面的通风效果
</p>
        """.strip()
        
        mileage_scroll = QTextEdit()
        mileage_scroll.setHtml(mileage_text)
        mileage_scroll.setReadOnly(True)
        mileage_layout.addWidget(mileage_scroll)
        
        tabs.addTab(mileage_tab, "掘进里程配置")
        
        # 第三页：频率控制策略
        freq_tab = QWidget()
        freq_layout = QVBoxLayout(freq_tab)
        
        freq_text = """
<h2 style="color: #2c3e50;">频率计算策略："频率区间+随机输出+缓冲执行"</h2>
<p style="font-size: 12px; line-height: 1.6; margin: 10px 0;">
本系统采用创新的频率控制策略，具有以下特点：
</p>

<h3 style="color: #3498db;">1. 频率区间分级（5Hz一级）</h3>
<ul style="line-height: 1.8;">
    <li><b>档位1（劣）：</b>满档运行，频率固定为基础频率fbase</li>
    <li><b>档位2-5：</b>根据档位对应的频率倍数区间，在区间内生成随机整数频率</li>
</ul>

<h3 style="color: #3498db;">2. 随机整数输出</h3>
<p style="line-height: 1.6;">
在确定的频率区间内生成<b>随机整数</b>作为输出频率，而非固定值。
<br><b>目的：</b>让运行中产生的数据具有更好的泛化性，便于第二阶段做机器学习寻优时建立更全面的数据库。
</p>

<h3 style="color: #3498db;">3. 缓冲执行机制（3Hz死区）</h3>
<p style="line-height: 1.6;">
计算出新频率后，与当前频率比较：
</p>
<ul style="line-height: 1.8;">
    <li>若相差 <b>&lt; 3Hz</b>：维持当前频率不变（死区控制）</li>
    <li>若相差 <b>≥ 3Hz</b>：应用新频率</li>
</ul>
<p style="color: #e74c3c; font-weight: bold; margin: 10px 0;">
<b>优势：</b>防止频繁调整，减少设备磨损，提高系统稳定性
</p>

<h3 style="color: #3498db;">4. 实际案例</h3>
<p style="line-height: 1.6;">
假设当前里程800m（基础频率30Hz），环境档位为4（良好）：
</p>
<ol style="line-height: 1.8;">
    <li>计算中心频率：30Hz × 0.5 = 15Hz</li>
    <li>确定频率区间：[13Hz, 18Hz]（约5Hz宽度）</li>
    <li>生成随机整数：例如16Hz</li>
    <li>与当前频率18Hz比较：差值2Hz &lt; 3Hz，维持18Hz不变</li>
</ol>
        """.strip()
        
        freq_scroll = QTextEdit()
        freq_scroll.setHtml(freq_text)
        freq_scroll.setReadOnly(True)
        freq_layout.addWidget(freq_scroll)
        
        tabs.addTab(freq_tab, "频率控制策略")
        
        # 第四页：主风机三档阶梯式调控
        main_fan_tab = QWidget()
        main_fan_layout = QVBoxLayout(main_fan_tab)
        
        main_fan_text = """
<h2 style="color: #2c3e50;">主风机三档阶梯式调控</h2>
<p style="font-size: 12px; line-height: 1.6; margin: 10px 0;">
基于风仓压力传感器的压力联动控制，确保系统总压稳定，防止因风管漏风等原因导致的系统"欠风"。
</p>

<table border="1" cellpadding="10" cellspacing="0" style="border-collapse: collapse; width: 100%; margin: 15px 0;">
    <tr style="background-color: #3498db; color: white;">
        <th>档位</th>
        <th>运行模式</th>
        <th>频率设定</th>
        <th>触发条件</th>
        <th>说明</th>
    </tr>
    <tr style="background-color: #d5f4e6;">
        <td style="text-align: center;"><b>第一档</b></td>
        <td><b>基础运行档</b></td>
        <td><b style="color: #27ae60;">fbase</b><br>（如30Hz）</td>
        <td>压力正常<br>≥ 0.15 MPa</td>
        <td>系统压力充足，基础频率运行，确保能耗最优</td>
    </tr>
    <tr style="background-color: #fff3cd;">
        <td style="text-align: center;"><b>第二档</b></td>
        <td><b>补偿运行档</b></td>
        <td><b style="color: #f39c12;">1.25 × fbase</b><br>（如37.5Hz）</td>
        <td>压力偏低<br>0.10~0.15 MPa<br>持续30秒</td>
        <td>压力略低但未危急，主风机自动升档补偿，增加送风量</td>
    </tr>
    <tr style="background-color: #f8d7da;">
        <td style="text-align: center;"><b>第三档</b></td>
        <td><b>紧急升档</b></td>
        <td><b style="color: #e74c3c;">1.5 × fbase</b><br>（如45Hz）</td>
        <td>压力极低<br>&lt; 0.10 MPa<br>或持续缺风</td>
        <td>系统严重"欠风"，主风机立即无延迟直接升档至紧急运行档</td>
    </tr>
</table>

<h3 style="color: #3498db;">降档逻辑</h3>
<ul style="line-height: 1.8;">
    <li><b>缓一缓：</b>无论是从第二档还是第三档降档，逻辑相同</li>
    <li><b>触发条件：</b>主风机升档运行后，风仓内压力恢复并持续稳定在正常压力基准值Pbase以上一段时间（例如60秒）</li>
    <li><b>执行动作：</b>主风机直接降回至基础运行档</li>
</ul>

<h3 style="color: #e74c3c;">控制核心总结</h3>
<p style="background-color: #f8f9fa; padding: 15px; border-left: 4px solid #e74c3c; margin: 15px 0; line-height: 1.6;">
主风机的控制策略是一种<b>非对称的、以慎为核心</b>的阶跃式控制：
<br>• <b>"芯"升档</b>（分两级，对严重欠风反应迅速）
<br>• <b>"降档"保守</b>（确保稳定后一次性归回基础档）
<br><br>
这样设计避免了主风机的频繁变频，在保证系统总压稳定的前提下，最大限度地实现了<b>节能与设备保护</b>。
</p>

<h3 style="color: #3498db;">压力传感器配置</h3>
<p style="line-height: 1.6;">
• <b>传感器数量：</b>2台主风机，各配置2个压力传感器（共4个）<br>
• <b>监测位置：</b>实时监测风仓内压力<br>
• <b>平均值计算：</b>2台传感器读数统计其平均值，作为日常运行的压力基准值<br>
• <b>容错机制：</b>2个传感器同时监测确保系统稳定性，为保证风仓压力值准确性，避免单点故障
</p>
        """.strip()
        
        main_fan_scroll = QTextEdit()
        main_fan_scroll.setHtml(main_fan_text)
        main_fan_scroll.setReadOnly(True)
        main_fan_layout.addWidget(main_fan_scroll)
        
        tabs.addTab(main_fan_tab, "主风机三档调控")
        
        layout.addWidget(tabs)
        
        # 关闭按钮
        close_btn = QPushButton("关闭")
        close_btn.clicked.connect(self.accept)
        close_btn.setStyleSheet("""
            QPushButton {
                background-color: #95a5a6;
                color: white;
                padding: 8px 30px;
                font-size: 11px;
                border-radius: 4px;
            }
            QPushButton:hover {
                background-color: #7f8c8d;
            }
        """)
        button_layout = QHBoxLayout()
        button_layout.addStretch()
        button_layout.addWidget(close_btn)
        button_layout.addStretch()
        layout.addLayout(button_layout)
        
        self.setLayout(layout)


def main():
    """主函数"""


    
# ==================== 通信配置对话框 ====================

class CommunicationConfigDialog(QDialog):
    """通信参数配置对话框"""
    
    def __init__(self, parent=None):
        super().__init__(parent)
        self.parent_window = parent
        self.setWindowTitle("通信配置")
        self.setMinimumWidth(500)
        self.init_ui()
        self.load_current_config()
    
    def init_ui(self):
        layout = QVBoxLayout(self)
        
        # 传感器配置组
        sensor_group = QGroupBox("传感器通信配置（RS485/Modbus RTU）")
        sensor_layout = QFormLayout(sensor_group)
        
        self.sensor_port_input = QLineEdit()
        self.sensor_port_input.setPlaceholderText("Windows: COM1  Linux: /dev/ttyUSB0")
        
        self.sensor_baudrate_input = QComboBox()
        self.sensor_baudrate_input.addItems(['9600', '19200', '38400', '57600', '115200'])
        self.sensor_baudrate_input.setCurrentText('9600')
        
        sensor_layout.addRow("串口号:", self.sensor_port_input)
        sensor_layout.addRow("波特率:", self.sensor_baudrate_input)
        
        # PLC配置组
        plc_group = QGroupBox("PLC通信配置（Modbus TCP）")
        plc_layout = QFormLayout(plc_group)
        
        self.plc_host_input = QLineEdit()
        self.plc_host_input.setPlaceholderText("192.168.1.100")
        
        self.plc_port_input = QSpinBox()
        self.plc_port_input.setRange(1, 65535)
        self.plc_port_input.setValue(502)
        
        plc_layout.addRow("IP地址:", self.plc_host_input)
        plc_layout.addRow("端口:", self.plc_port_input)
        
        # 按钮
        button_layout = QHBoxLayout()
        
        test_sensor_btn = QPushButton("测试传感器连接")
        test_sensor_btn.clicked.connect(self.test_sensor_connection)
        
        test_plc_btn = QPushButton("测试PLC连接")
        test_plc_btn.clicked.connect(self.test_plc_connection)
        
        save_btn = QPushButton("保存配置")
        save_btn.clicked.connect(self.save_config)
        save_btn.setStyleSheet("background-color: #27ae60; color: white; padding: 8px;")
        
        cancel_btn = QPushButton("取消")
        cancel_btn.clicked.connect(self.reject)
        
        button_layout.addWidget(test_sensor_btn)
        button_layout.addWidget(test_plc_btn)
        button_layout.addStretch()
        button_layout.addWidget(save_btn)
        button_layout.addWidget(cancel_btn)
        
        layout.addWidget(sensor_group)
        layout.addWidget(plc_group)
        layout.addLayout(button_layout)
    
    def load_current_config(self):
        """加载当前配置"""
        if self.parent_window:
            self.sensor_port_input.setText(self.parent_window.sensor_comm.port)
            self.sensor_baudrate_input.setCurrentText(str(self.parent_window.sensor_comm.baudrate))
            self.plc_host_input.setText(self.parent_window.plc_comm.host)
            self.plc_port_input.setValue(self.parent_window.plc_comm.port)
    
    def test_sensor_connection(self):
        """测试传感器连接"""
        port = self.sensor_port_input.text()
        baudrate = int(self.sensor_baudrate_input.currentText())
        
        if not port:
            QMessageBox.warning(self, "参数错误", "请输入串口号")
            return
        
        try:
            test_comm = SensorCommunication(port=port, baudrate=baudrate)
            if test_comm.connect():
                test_comm.disconnect()
                QMessageBox.information(self, "测试成功", 
                    f"✓ 传感器连接测试成功！\n\n"
                    f"串口: {port}\n"
                    f"波特率: {baudrate}"
                )
            else:
                QMessageBox.warning(self, "测试失败", 
                    f"✗ 传感器连接测试失败！\n\n"
                    f"请检查：\n"
                    f"1. 串口号是否正确\n"
                    f"2. RS485设备是否连接\n"
                    f"3. 驱动是否安装"
                )
        except Exception as e:
            QMessageBox.critical(self, "测试错误", f"测试过程出错:\n{str(e)}")
    
    def test_plc_connection(self):
        """测试PLC连接"""
        host = self.plc_host_input.text()
        port = self.plc_port_input.value()
        
        if not host:
            QMessageBox.warning(self, "参数错误", "请输入PLC IP地址")
            return
        
        try:
            test_comm = PLCCommunication(mode='tcp', host=host, port=port)
            if test_comm.connect():
                test_comm.disconnect()
                QMessageBox.information(self, "测试成功", 
                    f"✓ PLC连接测试成功！\n\n"
                    f"IP地址: {host}\n"
                    f"端口: {port}"
                )
            else:
                QMessageBox.warning(self, "测试失败", 
                    f"✗ PLC连接测试失败！\n\n"
                    f"请检查：\n"
                    f"1. IP地址是否正确\n"
                    f"2. 网络是否连通（ping测试）\n"
                    f"3. PLC是否运行\n"
                    f"4. Modbus TCP服务是否启用"
                )
        except Exception as e:
            QMessageBox.critical(self, "测试错误", f"测试过程出错:\n{str(e)}")
    
    def save_config(self):
        """保存配置到文件和内存"""
        port = self.sensor_port_input.text()
        baudrate = int(self.sensor_baudrate_input.currentText())
        host = self.plc_host_input.text()
        plc_port = self.plc_port_input.value()
        
        if not port or not host:
            QMessageBox.warning(self, "参数错误", "请填写完整的配置参数")
            return
        
        try:
            # 保存到配置文件
            config_path = 'config/system_config.json'
            if os.path.exists(config_path):
                with open(config_path, 'r', encoding='utf-8') as f:
                    config = json.load(f)
            else:
                config = {}
            
            config['sensor'] = {
                'port': port,
                'baudrate': baudrate
            }
            
            config['plc'] = {
                'mode': 'tcp',
                'host': host,
                'port': plc_port
            }
            
            os.makedirs('config', exist_ok=True)
            with open(config_path, 'w', encoding='utf-8') as f:
                json.dump(config, f, indent=4, ensure_ascii=False)
            
            # 更新父窗口的通信对象
            if self.parent_window:
                self.parent_window.sensor_comm = SensorCommunication(port=port, baudrate=baudrate)
                self.parent_window.plc_comm = PLCCommunication(mode='tcp', host=host, port=plc_port)
            
            QMessageBox.information(self, "保存成功", 
                "✓ 通信配置已保存！\n\n"
                "配置将在下次启动系统时生效。"
            )
            self.accept()
            
        except Exception as e:
            QMessageBox.critical(self, "保存失败", f"保存配置失败:\n{str(e)}")


# ==================== 主程序入口 ====================

def main():
    # 高DPI与像素缩放（需在创建QApplication之前设置，使用QCoreApplication以提高兼容性）
    try:
        from PyQt5.QtCore import QCoreApplication, Qt
        QCoreApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
        QCoreApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    except Exception:
        pass
    app = QApplication(sys.argv)
    # 全局中文字体，避免“滑动条调节”页签中文显示异常
    from PyQt5.QtGui import QFont
    app.setFont(QFont("Microsoft YaHei", 10))
    app.setApplicationName("钻爆法施工隧道智能通风控制系统")
    app.setApplicationVersion("6.0")
    window = VentilationControlSystem()
    window.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()

