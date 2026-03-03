import random
import time
import threading
import math
import heapq
from flask import Flask, render_template, jsonify
from datetime import datetime

app = Flask(__name__)

# 系统配置
NUM_CABINETS = 10
NUM_DRONES = 20
SIMULATION_SPEED = 5  # 模拟速度倍数
CHARGE_RATE = 0.5  # 充电速率 (%/秒)
CONSUMPTION_RATE = 0.02  # 飞行耗电速率 (%/秒)
DRONE_SPEED = 15  # 无人机速度 (米/秒)
GRID_SIZE = 50  # A*网格大小
OBSTACLE_PENALTY = 1000  # 障碍物区域的额外代价

# 武汉大学经纬度边界
WHU_BOUNDS = {
    'min_lat': 30.529,
    'max_lat': 30.547,
    'min_lng': 114.348,
    'max_lng': 114.367
}


# 生成两个特殊区域：超高建筑区和音量敏感区
def generate_special_areas():
    # 随机生成超高建筑区
    tall_building_area = {
        'name': '超高建筑区',
        'min_lat': random.uniform(WHU_BOUNDS['min_lat'], WHU_BOUNDS['max_lat'] - 0.005),
        'min_lng': random.uniform(WHU_BOUNDS['min_lng'], WHU_BOUNDS['max_lng'] - 0.005),
        'type': 'tall_building'
    }
    tall_building_area['max_lat'] = tall_building_area['min_lat'] + 0.005
    tall_building_area['max_lng'] = tall_building_area['min_lng'] + 0.005

    # 随机生成音量敏感区
    noise_sensitive_area = {
        'name': '音量敏感区',
        'min_lat': random.uniform(WHU_BOUNDS['min_lat'], WHU_BOUNDS['max_lat'] - 0.005),
        'min_lng': random.uniform(WHU_BOUNDS['min_lng'], WHU_BOUNDS['max_lng'] - 0.005),
        'type': 'noise_sensitive'
    }
    noise_sensitive_area['max_lat'] = noise_sensitive_area['min_lat'] + 0.005
    noise_sensitive_area['max_lng'] = noise_sensitive_area['min_lng'] + 0.005

    return [tall_building_area, noise_sensitive_area]


special_areas = generate_special_areas()


# 检查点是否在特殊区域内
def point_in_area(lat, lng, area):
    return area['min_lat'] <= lat <= area['max_lat'] and area['min_lng'] <= lng <= area['max_lng']


# 配送柜位置 (随机分布在武大校园内，避开特殊区域)
delivery_cabinets = []
for i in range(NUM_CABINETS):
    while True:
        lat = random.uniform(WHU_BOUNDS['min_lat'], WHU_BOUNDS['max_lat'])
        lng = random.uniform(WHU_BOUNDS['min_lng'], WHU_BOUNDS['max_lng'])

        # 检查是否在特殊区域内
        in_special_area = False
        for area in special_areas:
            if point_in_area(lat, lng, area):
                in_special_area = True
                break

        if not in_special_area:
            delivery_cabinets.append({
                'id': i,
                'name': f'配送柜{i + 1}',
                'lat': lat,
                'lng': lng,
                'orders': []
            })
            break

# 充电中心位置 (均匀分布两个，避开特殊区域)
charging_centers = []
for i in range(2):
    while True:
        lat = WHU_BOUNDS['min_lat'] + (0.3 + i * 0.4) * (WHU_BOUNDS['max_lat'] - WHU_BOUNDS['min_lat'])
        lng = WHU_BOUNDS['min_lng'] + (0.3 + i * 0.4) * (WHU_BOUNDS['max_lng'] - WHU_BOUNDS['min_lng'])

        # 检查是否在特殊区域内
        in_special_area = False
        for area in special_areas:
            if point_in_area(lat, lng, area):
                in_special_area = True
                break

        if not in_special_area:
            charging_centers.append({
                'id': i,
                'lat': lat,
                'lng': lng
            })
            break

# 无人机初始化
drones = []
for i in range(NUM_DRONES):
    center = charging_centers[i % 2]  # 均匀分配到两个充电中心
    drones.append({
        'id': i,
        'lat': center['lat'],
        'lng': center['lng'],
        'battery': 100,
        'status': 'idle',  # idle, charging, flying_to_pickup, flying_to_deliver, returning
        'current_order': None,
        'path': [],
        'speed': DRONE_SPEED,
        'total_distance': 0,
        'total_orders': 0,
        'cabinet_id': None,
        'charging_center_id': i % 2,
        'can_accept_order': True,  # 表示是否可以接单
        'using_astar': False  # 标记是否使用A*路径
    })

# 系统统计
stats = {
    'total_orders': 0,
    'completed_orders': 0,
    'pending_orders': 0,
    'average_delivery_time': 0,
    'total_delivery_time': 0,
    'start_time': datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
    'drone_utilization': [0] * NUM_DRONES,
    'astar_usage': 0  # 记录A*算法使用次数
}

# 订单队列
orders_queue = []
completed_orders = []


# 计算两点间距离 (米)
def calculate_distance(lat1, lng1, lat2, lng2):
    # 简化的距离计算，实际应用中应使用更精确的方法
    return math.sqrt((lat2 - lat1) ** 2 + (lng2 - lng1) ** 2) * 111320  # 1度≈111km


# 检查线段是否穿过特殊区域
def line_crosses_area(start_lat, start_lng, end_lat, end_lng):
    # 简化的检查：取线段上的10个点检查是否在特殊区域内
    steps = 10
    for i in range(1, steps):
        ratio = i / steps
        lat = start_lat + (end_lat - start_lat) * ratio
        lng = start_lng + (end_lng - start_lng) * ratio

        for area in special_areas:
            if point_in_area(lat, lng, area):
                return True
    return False


# A*算法实现
def a_star_path(start_lat, start_lng, end_lat, end_lng):
    stats['astar_usage'] += 1  # 记录A*使用次数

    # 创建网格
    grid_size = GRID_SIZE
    lat_step = (WHU_BOUNDS['max_lat'] - WHU_BOUNDS['min_lat']) / grid_size
    lng_step = (WHU_BOUNDS['max_lng'] - WHU_BOUNDS['min_lng']) / grid_size

    # 将坐标转换为网格索引
    def latlng_to_index(lat, lng):
        i = min(max(int((lat - WHU_BOUNDS['min_lat']) / lat_step), 0), grid_size - 1)
        j = min(max(int((lng - WHU_BOUNDS['min_lng']) / lng_step), 0), grid_size - 1)
        return (i, j)

    # 将网格索引转换为坐标
    def index_to_latlng(i, j):
        lat = WHU_BOUNDS['min_lat'] + (i + 0.5) * lat_step
        lng = WHU_BOUNDS['min_lng'] + (j + 0.5) * lng_step
        return (lat, lng)

    start_idx = latlng_to_index(start_lat, start_lng)
    end_idx = latlng_to_index(end_lat, end_lng)

    # 定义启发式函数（曼哈顿距离）
    def heuristic(a, b):
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    # 定义邻居方向（8个方向）
    directions = [(0, 1), (1, 0), (0, -1), (-1, 0),
                  (1, 1), (1, -1), (-1, 1), (-1, -1)]

    # 初始化数据结构
    open_set = []
    heapq.heappush(open_set, (0, start_idx))
    came_from = {}
    g_score = {start_idx: 0}
    f_score = {start_idx: heuristic(start_idx, end_idx)}

    while open_set:
        current = heapq.heappop(open_set)[1]

        if current == end_idx:
            # 重建路径
            path = []
            while current in came_from:
                path.append(index_to_latlng(current[0], current[1]))
                current = came_from[current]
            path.reverse()
            return path

        for dx, dy in directions:
            neighbor = (current[0] + dx, current[1] + dy)

            # 检查邻居是否在网格内
            if not (0 <= neighbor[0] < grid_size and 0 <= neighbor[1] < grid_size):
                continue

            # 计算移动代价（检查是否在特殊区域内）
            tentative_g_score = g_score[current] + 1
            neighbor_lat, neighbor_lng = index_to_latlng(neighbor[0], neighbor[1])

            # 如果在特殊区域内，增加额外代价
            for area in special_areas:
                if point_in_area(neighbor_lat, neighbor_lng, area):
                    tentative_g_score += OBSTACLE_PENALTY
                    break

            if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g_score
                f_score[neighbor] = tentative_g_score + heuristic(neighbor, end_idx)
                heapq.heappush(open_set, (f_score[neighbor], neighbor))

    # 如果找不到路径，返回直线路径
    return generate_straight_path(start_lat, start_lng, end_lat, end_lng, DRONE_SPEED)[0]


# 生成直线路径
def generate_straight_path(start_lat, start_lng, end_lat, end_lng, speed):
    path = []
    distance = calculate_distance(start_lat, start_lng, end_lat, end_lng)
    steps = max(1, int(distance / speed))  # 至少1步

    for i in range(steps + 1):
        ratio = i / steps
        lat = start_lat + (end_lat - start_lat) * ratio
        lng = start_lng + (end_lng - start_lng) * ratio
        path.append((lat, lng))

    return path, distance


# 生成路径点（带避障检查）
def generate_path(start_lat, start_lng, end_lat, end_lng, speed, drone):
    # 先检查直线路径是否穿过特殊区域
    if line_crosses_area(start_lat, start_lng, end_lat, end_lng):
        drone['using_astar'] = True
        path = a_star_path(start_lat, start_lng, end_lat, end_lng)
        # 计算A*路径的近似距离
        distance = 0
        for i in range(1, len(path)):
            distance += calculate_distance(path[i - 1][0], path[i - 1][1], path[i][0], path[i][1])
        return path, distance
    else:
        drone['using_astar'] = False
        return generate_straight_path(start_lat, start_lng, end_lat, end_lng, speed)


# 分配订单给无人机
def assign_order_to_drone(order):
    best_drone = None
    min_score = float('inf')

    for drone in drones:
        # 检查无人机是否可以接单
        if not drone['can_accept_order']:
            continue

        if drone['status'] != 'idle' and drone['status'] != 'charging':
            continue

        # 计算无人机当前位置到订单起点的距离
        if drone['status'] == 'idle':
            if drone['cabinet_id'] is not None:
                current_lat = delivery_cabinets[drone['cabinet_id']]['lat']
                current_lng = delivery_cabinets[drone['cabinet_id']]['lng']
            else:
                current_lat = charging_centers[drone['charging_center_id']]['lat']
                current_lng = charging_centers[drone['charging_center_id']]['lng']
        else:  # charging
            current_lat = charging_centers[drone['charging_center_id']]['lat']
            current_lng = charging_centers[drone['charging_center_id']]['lng']

        pickup_lat = delivery_cabinets[order['from_cabinet']]['lat']
        pickup_lng = delivery_cabinets[order['from_cabinet']]['lng']

        distance = calculate_distance(current_lat, current_lng, pickup_lat, pickup_lng)

        # 分数 = 距离 + (100 - 电量) * 0.5 (电量越低分数越高，越不容易被选中)
        score = distance + (100 - drone['battery']) * 0.5

        if score < min_score:
            min_score = score
            best_drone = drone

    if best_drone:
        best_drone['current_order'] = order
        if best_drone['status'] == 'charging':
            # 如果正在充电，需要先中断充电
            best_drone['status'] = 'idle'

        # 生成到取货点的路径
        if best_drone['cabinet_id'] is not None:
            current_lat = delivery_cabinets[best_drone['cabinet_id']]['lat']
            current_lng = delivery_cabinets[best_drone['cabinet_id']]['lng']
        else:
            current_lat = charging_centers[best_drone['charging_center_id']]['lat']
            current_lng = charging_centers[best_drone['charging_center_id']]['lng']

        pickup_lat = delivery_cabinets[order['from_cabinet']]['lat']
        pickup_lng = delivery_cabinets[order['from_cabinet']]['lng']

        path, distance = generate_path(current_lat, current_lng, pickup_lat, pickup_lng, best_drone['speed'],
                                       best_drone)
        best_drone['path'] = path
        best_drone['status'] = 'flying_to_pickup'
        best_drone['total_distance'] += distance
        return True

    return False


# 生成随机订单
def generate_order():
    from_cabinet = random.randint(0, NUM_CABINETS - 1)
    to_cabinet = random.randint(0, NUM_CABINETS - 1)
    while to_cabinet == from_cabinet:
        to_cabinet = random.randint(0, NUM_CABINETS - 1)

    order = {
        'id': stats['total_orders'] + 1,
        'from_cabinet': from_cabinet,
        'to_cabinet': to_cabinet,
        'status': 'pending',
        'generated_time': datetime.now().strftime("%H:%M:%S"),
        'assigned_time': None,
        'completed_time': None,
        'assigned_drone': None
    }

    orders_queue.append(order)
    stats['total_orders'] += 1
    stats['pending_orders'] += 1
    return order


# 更新无人机状态
def update_drones():
    for drone in drones:
        # 更新无人机接单能力状态
        if drone['battery'] < 25:
            # 电量低于25%，不能接单
            drone['can_accept_order'] = False
            # 如果空闲且电量低，自动返回充电中心
            if drone['status'] == 'idle' and drone['battery'] < 25:
                nearest_center = min(charging_centers, key=lambda x: calculate_distance(
                    drone['lat'], drone['lng'], x['lat'], x['lng']))
                path, distance = generate_path(
                    drone['lat'], drone['lng'], nearest_center['lat'], nearest_center['lng'], drone['speed'], drone)
                drone['path'] = path
                drone['status'] = 'returning'
                drone['total_distance'] += distance
        elif drone['status'] == 'charging' and drone['battery'] < 80:
            # 在充电中心但电量低于80%，不能接单
            drone['can_accept_order'] = False
        else:
            # 电量足够，可以接单
            drone['can_accept_order'] = True

        if drone['status'] == 'flying_to_pickup' or drone['status'] == 'flying_to_deliver' or drone[
            'status'] == 'returning':
            if drone['path']:
                # 更新位置
                next_pos = drone['path'].pop(0)
                drone['lat'] = next_pos[0]
                drone['lng'] = next_pos[1]

                # 更新电量
                drone['battery'] -= CONSUMPTION_RATE * SIMULATION_SPEED
                if drone['battery'] <= 0:
                    drone['battery'] = 0
                    # 紧急处理 - 返回最近充电中心
                    drone['status'] = 'returning'
                    nearest_center = min(charging_centers, key=lambda x: calculate_distance(
                        drone['lat'], drone['lng'], x['lat'], x['lng']))
                    path, distance = generate_path(
                        drone['lat'], drone['lng'], nearest_center['lat'], nearest_center['lng'], drone['speed'], drone)
                    drone['path'] = path
                    drone['total_distance'] += distance

            if not drone['path']:
                if drone['status'] == 'flying_to_pickup':
                    # 到达取货点，开始送货
                    order = drone['current_order']
                    from_lat = delivery_cabinets[order['from_cabinet']]['lat']
                    from_lng = delivery_cabinets[order['from_cabinet']]['lng']
                    to_lat = delivery_cabinets[order['to_cabinet']]['lat']
                    to_lng = delivery_cabinets[order['to_cabinet']]['lng']

                    path, distance = generate_path(from_lat, from_lng, to_lat, to_lng, drone['speed'], drone)
                    drone['path'] = path
                    drone['status'] = 'flying_to_deliver'
                    drone['total_distance'] += distance

                elif drone['status'] == 'flying_to_deliver':
                    # 到达送货点
                    order = drone['current_order']
                    order['status'] = 'completed'
                    order['completed_time'] = datetime.now().strftime("%H:%M:%S")
                    order['assigned_drone'] = drone['id']

                    # 计算配送时间
                    generated_time = datetime.strptime(order['generated_time'], "%H:%M:%S")
                    completed_time = datetime.strptime(order['completed_time'], "%H:%M:%S")
                    delivery_time = (completed_time - generated_time).total_seconds()

                    stats['completed_orders'] += 1
                    stats['pending_orders'] -= 1
                    stats['total_delivery_time'] += delivery_time
                    if stats['completed_orders'] > 0:
                        stats['average_delivery_time'] = stats['total_delivery_time'] / stats['completed_orders']
                    stats['drone_utilization'][drone['id']] += 1

                    completed_orders.append(order)
                    drone['total_orders'] += 1

                    # 检查电量决定下一步
                    if drone['battery'] < 25:
                        # 电量低，返回充电中心
                        nearest_center = min(charging_centers, key=lambda x: calculate_distance(
                            drone['lat'], drone['lng'], x['lat'], x['lng']))
                        path, distance = generate_path(
                            drone['lat'], drone['lng'], nearest_center['lat'], nearest_center['lng'], drone['speed'],
                            drone)
                        drone['path'] = path
                        drone['status'] = 'returning'
                        drone['total_distance'] += distance
                    else:
                        # 留在当前配送柜待机
                        drone['status'] = 'idle'
                        drone['cabinet_id'] = order['to_cabinet']
                        drone['current_order'] = None

                elif drone['status'] == 'returning':
                    # 到达充电中心
                    drone['status'] = 'charging'
                    drone['cabinet_id'] = None
                    drone['current_order'] = None
                    drone['using_astar'] = False
                    drone['charging_center_id'] = next((i for i, center in enumerate(charging_centers)
                                                        if center['lat'] == drone['lat'] and center['lng'] == drone[
                                                            'lng']), 0)

        elif drone['status'] == 'charging':
            # 充电
            drone['battery'] += CHARGE_RATE * SIMULATION_SPEED
            if drone['battery'] >= 100:
                drone['battery'] = 100
                drone['status'] = 'idle'


# 分配订单
def assign_orders():
    for order in orders_queue:
        if order['status'] == 'pending':
            if assign_order_to_drone(order):
                order['status'] = 'assigned'
                order['assigned_time'] = datetime.now().strftime("%H:%M:%S")


# 添加系统状态控制
system_running = True  # 全局变量控制系统运行状态
system_lock = threading.Lock()  # 用于线程安全的锁


# 模拟循环
def simulation_loop():
    global system_running
    while True:
        with system_lock:
            if system_running:
                # 随机生成订单
                if random.random() < 0.2:  # 20%的概率生成新订单
                    generate_order()

                # 更新无人机状态
                update_drones()

                # 分配订单
                assign_orders()
            else:
                # 系统停止状态，只更新无人机返回充电中心
                update_drones_in_stop_mode()

        time.sleep(1 / SIMULATION_SPEED)


# 系统停止时的无人机更新逻辑
def update_drones_in_stop_mode():
    for drone in drones:
        # 如果无人机空闲或在充电中心，不需要额外处理
        if drone['status'] == 'idle' or drone['status'] == 'charging':
            continue

        # 如果正在执行订单，继续完成当前路径
        if drone['path']:
            # 更新位置
            next_pos = drone['path'].pop(0)
            drone['lat'] = next_pos[0]
            drone['lng'] = next_pos[1]

            # 更新电量
            drone['battery'] -= CONSUMPTION_RATE * SIMULATION_SPEED
            if drone['battery'] <= 0:
                drone['battery'] = 0

        # 当无人机到达当前目标点
        if not drone['path']:
            if drone['status'] == 'flying_to_pickup':
                # 到达取货点，直接开始送货
                order = drone['current_order']
                from_lat = delivery_cabinets[order['from_cabinet']]['lat']
                from_lng = delivery_cabinets[order['from_cabinet']]['lng']
                to_lat = delivery_cabinets[order['to_cabinet']]['lat']
                to_lng = delivery_cabinets[order['to_cabinet']]['lng']

                path, distance = generate_path(from_lat, from_lng, to_lat, to_lng, drone['speed'], drone)
                drone['path'] = path
                drone['status'] = 'flying_to_deliver'
                drone['total_distance'] += distance

            elif drone['status'] == 'flying_to_deliver':
                # 到达送货点，完成订单
                order = drone['current_order']
                order['status'] = 'completed'
                order['completed_time'] = datetime.now().strftime("%H:%M:%S")
                order['assigned_drone'] = drone['id']

                # 计算配送时间
                generated_time = datetime.strptime(order['generated_time'], "%H:%M:%S")
                completed_time = datetime.strptime(order['completed_time'], "%H:%M:%S")
                delivery_time = (completed_time - generated_time).total_seconds()

                stats['completed_orders'] += 1
                stats['pending_orders'] -= 1
                stats['total_delivery_time'] += delivery_time
                if stats['completed_orders'] > 0:
                    stats['average_delivery_time'] = stats['total_delivery_time'] / stats['completed_orders']
                stats['drone_utilization'][drone['id']] += 1

                completed_orders.append(order)
                drone['total_orders'] += 1

                # 完成后立即返回充电中心
                nearest_center = min(charging_centers, key=lambda x: calculate_distance(
                    drone['lat'], drone['lng'], x['lat'], x['lng']))
                path, distance = generate_path(
                    drone['lat'], drone['lng'], nearest_center['lat'], nearest_center['lng'], drone['speed'], drone)
                drone['path'] = path
                drone['status'] = 'returning'
                drone['total_distance'] += distance

            elif drone['status'] == 'returning':
                # 到达充电中心
                drone['status'] = 'charging'
                drone['cabinet_id'] = None
                drone['current_order'] = None
                drone['using_astar'] = False
                drone['charging_center_id'] = next((i for i, center in enumerate(charging_centers)
                                                    if center['lat'] == drone['lat'] and center['lng'] == drone['lng']),
                                                   0)




# Flask路由
@app.route('/')
def index():
    return render_template('index.html', special_areas=special_areas)


# 在get_data路由中添加系统状态
@app.route('/get_data')
def get_data():
    # 准备前端需要的数据
    data = {
        'drones': drones,
        'cabinets': delivery_cabinets,
        'charging_centers': charging_centers,
        'stats': {
            **stats,
            'system_running': system_running  # 添加系统运行状态
        },
        'orders_queue': orders_queue,
        'completed_orders': completed_orders[-10:],  # 返回最近10个完成的订单
        'timestamp': datetime.now().strftime("%H:%M:%S"),
        'special_areas': special_areas
    }
    return jsonify(data)


# 添加系统控制路由
@app.route('/start_system')
def start_system():
    global system_running
    with system_lock:
        system_running = True
    return jsonify({'status': 'success', 'message': '系统已开始运行'})


@app.route('/stop_system')
def stop_system():
    global system_running
    with system_lock:
        system_running = False

        # 将所有空闲无人机直接送回充电中心
        for drone in drones:
            if drone['status'] == 'idle':
                nearest_center = min(charging_centers, key=lambda x: calculate_distance(
                    drone['lat'], drone['lng'], x['lat'], x['lng']))
                path, distance = generate_path(
                    drone['lat'], drone['lng'], nearest_center['lat'], nearest_center['lng'], drone['speed'], drone)
                drone['path'] = path
                drone['status'] = 'returning'
                drone['total_distance'] += distance

    return jsonify({'status': 'success', 'message': '预警已启动，所有无人机正在返回充电中心'})


if __name__ == '__main__':
    # 将启动模拟线程放到这里，确保只有直接运行这个文件时才会启动！
    sim_thread = threading.Thread(target=simulation_loop)
    sim_thread.daemon = True
    sim_thread.start()

    # 关闭 use_reloader 防止 Flask 启动两次导致线程冲突、风扇狂转
    app.run(debug=True, use_reloader=False)
