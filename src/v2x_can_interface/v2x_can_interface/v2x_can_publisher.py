import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64
import can
import cantools
import threading

class V2XCanNode(Node):
    def __init__(self):
        super().__init__('v2x_tl_can_node')
        
        # --- [1] 파라미터 및 변수 초기화 ---
        # 실행하신 로그를 바탕으로 절대 경로를 세팅했습니다.
        self.dbc_file_path = '/home/kiapi/V2X_TL_ws/src/v2x_can_interface/v2x_can_interface/V2X_TL_KIAPI.dbc'
        self.target_can_id = 0x131
        self.latest_data = None
        self.data_lock = threading.Lock()
        
        # 각각의 변수(Signal) 퍼블리셔를 저장할 딕셔너리
        self.publishers_dict = {}
        
        # --- [2] DBC 파일 로드 및 시그널 정보 캐싱 ---
        try:
            self.db = cantools.database.load_file(self.dbc_file_path)
            self.get_logger().info(f"DBC 파일 로드 성공: {self.dbc_file_path}")
            
            # 시그널 정보 캐싱 (타입 불일치 오류 방지용)
            self.signal_info = {}
            message = self.db.get_message_by_frame_id(self.target_can_id)
            for signal in message.signals:
                name_upper = signal.name.upper()
                is_numeric = any(suffix in name_upper for suffix in ['TIMING', 'TMP', 'SEQ'])
                self.signal_info[signal.name] = {
                    'scale': signal.scale,
                    'offset': signal.offset,
                    'is_numeric': is_numeric
                }
            self.get_logger().info("DBC 시그널 정보 캐싱 성공")
        except Exception as e:
            self.get_logger().error(f"DBC 로드 또는 시그널 캐싱 실패: {e}")
            raise e

        # --- [3] CAN 인터페이스 설정 ---
        try:
            # 성공하셨던 can1 채널로 고정
            self.bus = can.interface.Bus(interface='socketcan', channel='can1', bitrate=500000)
            self.get_logger().info("CAN 버스 연결 성공 (채널: can1)")
        except Exception as e:
            self.get_logger().error(f"CAN 버스 연결 실패: {e}")
            raise e

        # --- [4] ROS2 Timer 설정 (10Hz) ---
        publish_period = 0.1
        self.timer = self.create_timer(publish_period, self.timer_callback)
        
        # --- [5] CAN 수신 스레드 시작 ---
        self.is_running = True
        self.receive_thread = threading.Thread(target=self.can_receive_loop, daemon=True)
        self.receive_thread.start()

    def format_can_data(self, data):
        if not data:
            return "No data"

        def format_timing(val):
            if isinstance(val, (int, float)):
                return f"{float(val):5.1f}s"
            val_str = str(val)
            return f"{val_str:>6}"

        def get_colored_state(state):
            state_str = str(state)
            state_upper = state_str.upper()
            if 'RED' in state_upper:
                return f"\033[91m{state_str}\033[0m"
            elif 'YELLOW' in state_upper:
                return f"\033[93m{state_str}\033[0m"
            elif 'GREEN' in state_upper:
                return f"\033[92m{state_str}\033[0m"
            elif 'OFF' in state_upper:
                return f"\033[90m{state_str}\033[0m"
            else:
                return f"\033[97m{state_str}\033[0m"

        seq = data.get('CVIB_TRAFFIC_SEQ', 0)
        if hasattr(seq, 'value'):
            seq = seq.value
        else:
            try:
                seq = int(seq)
            except:
                seq = str(seq)

        str_state = data.get('CVIB_STR_STATE', 'Unknown')
        str_time = data.get('CVIB_STR_TIMING', 0.0)
        left_state = data.get('CVIB_LEFT_STATE', 'Unknown')
        left_time = data.get('CVIB_LEFT_TIMING', 0.0)
        right_state = data.get('CVIB_RIGHT_STATE', 'Unknown')
        right_time = data.get('CVIB_RIGHT_TIMING', 0.0)

        # Convert NamedSignalValue or other objects to clean string
        str_state_str = str(str_state)
        left_state_str = str(left_state)
        right_state_str = str(right_state)

        c_str_state = get_colored_state(str_state_str)
        c_left_state = get_colored_state(left_state_str)
        c_right_state = get_colored_state(right_state_str)

        formatted = (
            f"Seq: {seq:<3} | "
            f"STR: [{c_str_state} | {format_timing(str_time)}] | "
            f"LEFT: [{c_left_state} | {format_timing(left_time)}] | "
            f"RIGHT: [{c_right_state} | {format_timing(right_time)}]"
        )
        return formatted

    def can_receive_loop(self):
        self.get_logger().info("CAN 수신 스레드 시작...")
        while self.is_running and rclpy.ok():
            try:
                msg = self.bus.recv(timeout=1.0)
                if msg is not None and msg.arbitration_id == self.target_can_id:
                    decoded_data = self.db.decode_message(msg.arbitration_id, msg.data)
                    
                    # 수신된 데이터 로깅 (확인용)
                    formatted_msg = self.format_can_data(decoded_data)
                    self.get_logger().info(f"[RX 0x131] {formatted_msg}")
                    
                    with self.data_lock:
                        self.latest_data = decoded_data
            except Exception as e:
                pass # 수신 타임아웃 등 자잘한 에러는 무시

    def timer_callback(self):
        """10Hz 주기로 실행되며, 캐싱된 DBC 시그널 정보에 따라 일관된 타입으로 퍼블리시"""
        with self.data_lock:
            data_to_publish = self.latest_data
        
        if data_to_publish is not None:
            for signal_name, value in data_to_publish.items():
                
                # ROS2 토픽 이름 생성 (예: /v2x_131/cvib_str_state)
                topic_name = f'v2x_131/{signal_name.lower()}'
                
                # 캐시된 시그널 정보 가져오기 (없으면 기본값으로 판단)
                sig_info = self.signal_info.get(signal_name, {
                    'scale': 1.0,
                    'offset': 0.0,
                    'is_numeric': isinstance(value, (int, float)) and type(value).__name__ != 'NamedSignalValue'
                })
                
                # --- 데이터 타입 분류 및 퍼블리셔 생성 ---
                if sig_info['is_numeric']:
                    # 숫자형 데이터 (Float64)
                    if signal_name not in self.publishers_dict:
                        self.publishers_dict[signal_name] = self.create_publisher(Float64, topic_name, 10)
                    
                    # NamedSignalValue인 경우 raw 값에 scale/offset 적용하여 physical value 계산
                    if type(value).__name__ == 'NamedSignalValue':
                        val_float = float(value.value * sig_info['scale'] + sig_info['offset'])
                    else:
                        val_float = float(value)
                        
                    msg = Float64()
                    msg.data = val_float
                else:
                    # 문자열 또는 Enum 객체 데이터 (String)
                    if signal_name not in self.publishers_dict:
                        self.publishers_dict[signal_name] = self.create_publisher(String, topic_name, 10)
                    
                    msg = String()
                    msg.data = str(value)
                    
                self.publishers_dict[signal_name].publish(msg)

    def cleanup(self):
        self.is_running = False
        if hasattr(self, 'receive_thread'):
            self.receive_thread.join(timeout=2.0)
        if hasattr(self, 'bus'):
            self.bus.shutdown()
        self.get_logger().info("노드 및 CAN 버스 종료 완료.")

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = V2XCanNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f"Exception in main: {e}")
    finally:
        if node is not None:
            node.cleanup()
            node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()