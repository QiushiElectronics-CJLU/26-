/*
 * 地图模块：读取内部格子编号配置并执行固定内存的四邻接 A* 搜索。
 * 路径接入步骤：任务层先用 Map_Plan 生成并保存路径，再对每帧新雷达
 * 坐标和航向调用 NavExecutor_Update。RUNNING 时任务层将其速度命令交给
 * Task_Motor_Flag；ARRIVED 或 ERROR 时任务层停车并结束路径执行。本模块
 * 只规划，不读取传感器、不更新 PID，也不控制电机。障碍或终点配置变化后
 * 才重新调用 Map_Plan；PID 参数由系统配置，执行时不可与其他逻辑并发使用
 * PID_angle。完整示例和状态处理约定见 map.h 文件头注释。
 */
#include "map.h"

#include <stddef.h>

/* 在此填写障碍格编号，例如 {12U, 13U, 25U}；空配置使用哨兵值。 */
#if defined(MAP_TEST_MODE)
static const uint8_t map_obstacle_cell_ids[] =
{
    0U, 1U, 11U, 21U, 45U, 54U, 56U, 65U
};
/* 主机测试配置：目标分别位于编号 3 和 23。 */
static const uint8_t map_goal_cell_ids[2U] = {3U, 23U};
#else
static const uint8_t map_obstacle_cell_ids[] = {255U};
/* 将此处哨兵替换为两个安全区前方的可通行格子编号。 */
static const uint8_t map_goal_cell_ids[2U] =
{
    255U,
    255U
};
#endif

/* 未填写的障碍格或目标格编号。 */
#define MAP_CELL_ID_NONE (255U)
/* 两个安全区前方目标的数量。 */
#define MAP_GOAL_COUNT (2U)
/* A* 内部无父节点标记。 */
#define MAP_NO_PARENT (255U)
/* A* 堆中未登记节点的位置标记。 */
#define MAP_HEAP_NOT_QUEUED (255U)

/* 按内部编号表生成本次规划使用的阻塞格数组。 */
static uint8_t Map_BuildGrid(uint8_t blocked_cells[MAP_CELL_COUNT]);
/* 计算节点到目标的曼哈顿距离。 */
static uint16_t Map_GetHeuristic(uint8_t cell_id, uint8_t goal_id);
/* 比较两个节点的 A* 优先级。 */
static uint8_t Map_IsHigherPriority(
    uint8_t left_id,
    uint8_t right_id,
    const uint16_t g_score[MAP_CELL_COUNT],
    uint8_t goal_id);
/* 向固定容量最小堆插入或更新节点。 */
static void Map_HeapPush(
    uint8_t cell_id,
    uint8_t heap[MAP_CELL_COUNT],
    uint8_t *heap_count,
    uint8_t heap_position[MAP_CELL_COUNT],
    const uint16_t g_score[MAP_CELL_COUNT],
    uint8_t goal_id);
/* 从固定容量最小堆移除优先级最高的节点。 */
static uint8_t Map_HeapPop(
    uint8_t heap[MAP_CELL_COUNT],
    uint8_t *heap_count,
    uint8_t heap_position[MAP_CELL_COUNT],
    const uint16_t g_score[MAP_CELL_COUNT],
    uint8_t goal_id);
/* 交换堆节点并同步节点位置索引。 */
static void Map_HeapSwap(
    uint8_t heap_idx_a,
    uint8_t heap_idx_b,
    uint8_t heap[MAP_CELL_COUNT],
    uint8_t heap_position[MAP_CELL_COUNT]);

/**
 * @brief 根据内部编号表生成通行地图并验证所有障碍编号。
 * @param blocked_cells 接收阻塞状态的 100 格数组。
 * @return 配置有效时返回一，否则返回零。
 */
static uint8_t Map_BuildGrid(uint8_t blocked_cells[MAP_CELL_COUNT])
{
    size_t obstacle_idx;
    uint8_t cell_id;

    /* 默认所有格子可通行，再按内部编号表逐格标记障碍。 */
    for (cell_id = 0U; cell_id < MAP_CELL_COUNT; cell_id++)
    {
        blocked_cells[cell_id] = 0U;
    }
    for (obstacle_idx = 0U;
         obstacle_idx < sizeof(map_obstacle_cell_ids) /
                        sizeof(map_obstacle_cell_ids[0]);
         obstacle_idx++)
    {
        cell_id = map_obstacle_cell_ids[obstacle_idx];
        if (cell_id == MAP_CELL_ID_NONE)
        {
            continue;
        }
        if (cell_id >= MAP_CELL_COUNT)
        {
            return 0U;
        }
        blocked_cells[cell_id] = 1U;
    }
    return 1U;
}

/**
 * @brief 使用四邻接 A* 输出从雷达当前格到指定安全区前方的编号路径。
 * @param radar_x_mm 雷达地图 X 坐标，单位毫米。
 * @param radar_y_mm 雷达地图 Y 坐标，单位毫米。
 * @param goal_id 安全区选择编号，0 为 A，1 为 B。
 * @param path_cell_ids 接收行优先格子编号路径的调用方数组。
 * @param path_capacity 调用方数组容量，单位为格子数。
 * @param path_count 接收实际路径长度的变量。
 * @return 规划成功返回 MAP_RESULT_OK，否则返回 MAP_RESULT_ERROR。
 */
Map_Result_t Map_Plan(uint16_t radar_x_mm,
                      uint16_t radar_y_mm,
                      uint8_t goal_id,
                      uint8_t *path_cell_ids,
                      uint8_t path_capacity,
                      uint8_t *path_count)
{
    static const int8_t neighbor_delta_x[4U] = {1, 0, -1, 0};
    static const int8_t neighbor_delta_y[4U] = {0, 1, 0, -1};
    uint8_t blocked_cells[MAP_CELL_COUNT];
    uint16_t g_score[MAP_CELL_COUNT];
    uint8_t parent[MAP_CELL_COUNT];
    uint8_t heap[MAP_CELL_COUNT];
    uint8_t heap_position[MAP_CELL_COUNT];
    uint8_t node_closed[MAP_CELL_COUNT];
    uint8_t reverse_path[MAP_CELL_COUNT];
    uint8_t start_x_idx;
    uint8_t start_y_idx;
    uint8_t start_id;
    uint8_t goal_cell_id;
    uint8_t heap_count = 0U;
    uint8_t reverse_count = 0U;
    uint8_t current_id;
    uint8_t found_goal = 0U;
    uint8_t cell_id;
    uint8_t neighbor_idx;
    uint8_t neighbor_id;
    uint8_t neighbor_x_idx;
    uint8_t neighbor_y_idx;
    uint8_t path_idx;

    /* 所有失败路径统一先清空长度，路径数组仅在成功时写入。 */
    if (path_count != NULL)
    {
        *path_count = 0U;
    }
    if ((path_count == NULL) || (path_cell_ids == NULL) ||
        (path_capacity == 0U) || (goal_id >= MAP_GOAL_COUNT) ||
        (radar_x_mm >= MAP_COLS * MAP_CELL_SIZE_MM) ||
        (radar_y_mm >= MAP_ROWS * MAP_CELL_SIZE_MM))
    {
        return MAP_RESULT_ERROR;
    }

    /* 校验内部地图和所选目标，避免使用未填写的占位编号。 */
    if (Map_BuildGrid(blocked_cells) == 0U)
    {
        return MAP_RESULT_ERROR;
    }
    goal_cell_id = map_goal_cell_ids[goal_id];
    if ((goal_cell_id >= MAP_CELL_COUNT) ||
        (blocked_cells[goal_cell_id] != 0U))
    {
        return MAP_RESULT_ERROR;
    }

    /* 将雷达毫米坐标换算成行优先编号 y * 10 + x。 */
    start_x_idx = (uint8_t)(radar_x_mm / MAP_CELL_SIZE_MM);
    start_y_idx = (uint8_t)(radar_y_mm / MAP_CELL_SIZE_MM);
    start_id = (uint8_t)(start_y_idx * MAP_COLS + start_x_idx);

    /* 初始化 A* 固定长度工作区。 */
    for (cell_id = 0U; cell_id < MAP_CELL_COUNT; cell_id++)
    {
        g_score[cell_id] = UINT16_MAX;
        parent[cell_id] = MAP_NO_PARENT;
        heap_position[cell_id] = MAP_HEAP_NOT_QUEUED;
        node_closed[cell_id] = 0U;
    }
    g_score[start_id] = 0U;
    Map_HeapPush(start_id, heap, &heap_count, heap_position,
                 g_score, goal_cell_id);

    /* 按 +X、+Y、-X、-Y 顺序扩展，不允许进入障碍格。 */
    while (heap_count > 0U)
    {
        current_id = Map_HeapPop(heap, &heap_count, heap_position,
                                 g_score, goal_cell_id);
        if (current_id == goal_cell_id)
        {
            found_goal = 1U;
            break;
        }
        node_closed[current_id] = 1U;

        for (neighbor_idx = 0U; neighbor_idx < 4U; neighbor_idx++)
        {
            int16_t candidate_x;
            int16_t candidate_y;

            candidate_x = (int16_t)((int16_t)(current_id % MAP_COLS) +
                                     (int16_t)neighbor_delta_x[neighbor_idx]);
            candidate_y = (int16_t)((int16_t)(current_id / MAP_COLS) +
                                     (int16_t)neighbor_delta_y[neighbor_idx]);
            if ((candidate_x < 0) || (candidate_x >= (int16_t)MAP_COLS) ||
                (candidate_y < 0) || (candidate_y >= (int16_t)MAP_ROWS))
            {
                continue;
            }

            neighbor_x_idx = (uint8_t)candidate_x;
            neighbor_y_idx = (uint8_t)candidate_y;
            neighbor_id = (uint8_t)(neighbor_y_idx * MAP_COLS +
                                    neighbor_x_idx);
            if ((blocked_cells[neighbor_id] != 0U) ||
                (node_closed[neighbor_id] != 0U))
            {
                continue;
            }

            if ((uint16_t)(g_score[current_id] + 1U) <
                g_score[neighbor_id])
            {
                g_score[neighbor_id] = (uint16_t)(g_score[current_id] + 1U);
                parent[neighbor_id] = current_id;
                Map_HeapPush(neighbor_id, heap, &heap_count,
                             heap_position, g_score, goal_cell_id);
            }
        }
    }

    /* 无路或父节点链异常时不触碰调用方路径数组。 */
    if (found_goal == 0U)
    {
        return MAP_RESULT_ERROR;
    }
    cell_id = goal_cell_id;
    while (reverse_count < MAP_CELL_COUNT)
    {
        reverse_path[reverse_count] = cell_id;
        reverse_count++;
        if (cell_id == start_id)
        {
            break;
        }
        if (parent[cell_id] == MAP_NO_PARENT)
        {
            return MAP_RESULT_ERROR;
        }
        cell_id = parent[cell_id];
    }
    if ((reverse_path[reverse_count - 1U] != start_id) ||
        (reverse_count > path_capacity))
    {
        return MAP_RESULT_ERROR;
    }

    /* 路径完整且容量充足后，按起点到终点顺序输出格子编号。 */
    for (path_idx = 0U; path_idx < reverse_count; path_idx++)
    {
        path_cell_ids[path_idx] = reverse_path[reverse_count - 1U - path_idx];
    }
    *path_count = reverse_count;
    return MAP_RESULT_OK;
}

/**
 * @brief 计算两个行优先编号节点间的曼哈顿启发距离。
 * @param cell_id 当前格子编号。
 * @param goal_id 目标格子编号。
 * @return 两格之间的曼哈顿距离。
 */
static uint16_t Map_GetHeuristic(uint8_t cell_id, uint8_t goal_id)
{
    uint8_t cell_x;
    uint8_t cell_y;
    uint8_t goal_x;
    uint8_t goal_y;
    uint8_t delta_x;
    uint8_t delta_y;

    cell_x = (uint8_t)(cell_id % MAP_COLS);
    cell_y = (uint8_t)(cell_id / MAP_COLS);
    goal_x = (uint8_t)(goal_id % MAP_COLS);
    goal_y = (uint8_t)(goal_id / MAP_COLS);
    delta_x = (cell_x > goal_x) ? (uint8_t)(cell_x - goal_x) :
                                  (uint8_t)(goal_x - cell_x);
    delta_y = (cell_y > goal_y) ? (uint8_t)(cell_y - goal_y) :
                                  (uint8_t)(goal_y - cell_y);
    return (uint16_t)(delta_x + delta_y);
}

/**
 * @brief 比较两个节点的 f 值并按编号稳定打破平局。
 * @param left_id 左侧待比较节点。
 * @param right_id 右侧待比较节点。
 * @param g_score 各节点当前实际代价数组。
 * @param goal_id 目标格子编号。
 * @return 左侧优先级更高时返回一，否则返回零。
 */
static uint8_t Map_IsHigherPriority(
    uint8_t left_id,
    uint8_t right_id,
    const uint16_t g_score[MAP_CELL_COUNT],
    uint8_t goal_id)
{
    uint16_t left_f;
    uint16_t right_f;

    left_f = (uint16_t)(g_score[left_id] +
                        Map_GetHeuristic(left_id, goal_id));
    right_f = (uint16_t)(g_score[right_id] +
                         Map_GetHeuristic(right_id, goal_id));
    if (left_f != right_f)
    {
        return (left_f < right_f) ? 1U : 0U;
    }
    return (left_id < right_id) ? 1U : 0U;
}

/**
 * @brief 向二叉最小堆插入新节点或调整其优先级。
 * @param cell_id 待插入或更新的格子编号。
 * @param heap 保存格子编号的最小堆。
 * @param heap_count 堆中节点数。
 * @param heap_position 节点对应的堆位置数组。
 * @param g_score 各节点当前实际代价数组。
 * @param goal_id 目标格子编号。
 * @return 无。
 */
static void Map_HeapPush(uint8_t cell_id,
                         uint8_t heap[MAP_CELL_COUNT],
                         uint8_t *heap_count,
                         uint8_t heap_position[MAP_CELL_COUNT],
                         const uint16_t g_score[MAP_CELL_COUNT],
                         uint8_t goal_id)
{
    uint8_t position;

    if (heap_position[cell_id] == MAP_HEAP_NOT_QUEUED)
    {
        position = *heap_count;
        heap[position] = cell_id;
        heap_position[cell_id] = position;
        (*heap_count)++;
    }
    else
    {
        position = heap_position[cell_id];
    }

    while (position > 0U)
    {
        uint8_t parent_position;

        parent_position = (uint8_t)((position - 1U) / 2U);
        if (Map_IsHigherPriority(heap[position], heap[parent_position],
                                 g_score, goal_id) == 0U)
        {
            break;
        }
        Map_HeapSwap(position, parent_position, heap, heap_position);
        position = parent_position;
    }
}

/**
 * @brief 弹出 A* 当前优先级最高的节点。
 * @param heap 保存格子编号的最小堆。
 * @param heap_count 堆中节点数。
 * @param heap_position 节点对应的堆位置数组。
 * @param g_score 各节点当前实际代价数组。
 * @param goal_id 目标格子编号。
 * @return 被移除的格子编号。
 */
static uint8_t Map_HeapPop(uint8_t heap[MAP_CELL_COUNT],
                           uint8_t *heap_count,
                           uint8_t heap_position[MAP_CELL_COUNT],
                           const uint16_t g_score[MAP_CELL_COUNT],
                           uint8_t goal_id)
{
    uint8_t result;
    uint8_t position = 0U;

    result = heap[0U];
    (*heap_count)--;
    heap_position[result] = MAP_HEAP_NOT_QUEUED;
    if (*heap_count > 0U)
    {
        heap[0U] = heap[*heap_count];
        heap_position[heap[0U]] = 0U;
        while (1)
        {
            uint8_t left_position;
            uint8_t right_position;
            uint8_t best_position;

            left_position = (uint8_t)(position * 2U + 1U);
            right_position = (uint8_t)(left_position + 1U);
            best_position = position;
            if ((left_position < *heap_count) &&
                (Map_IsHigherPriority(heap[left_position],
                                     heap[best_position], g_score,
                                     goal_id) != 0U))
            {
                best_position = left_position;
            }
            if ((right_position < *heap_count) &&
                (Map_IsHigherPriority(heap[right_position],
                                     heap[best_position], g_score,
                                     goal_id) != 0U))
            {
                best_position = right_position;
            }
            if (best_position == position)
            {
                break;
            }
            Map_HeapSwap(position, best_position, heap, heap_position);
            position = best_position;
        }
    }
    return result;
}

/**
 * @brief 交换堆中两个节点并更新节点位置。
 * @param heap_idx_a 第一个堆位置。
 * @param heap_idx_b 第二个堆位置。
 * @param heap 保存格子编号的最小堆。
 * @param heap_position 节点对应的堆位置数组。
 * @return 无。
 */
static void Map_HeapSwap(uint8_t heap_idx_a,
                         uint8_t heap_idx_b,
                         uint8_t heap[MAP_CELL_COUNT],
                         uint8_t heap_position[MAP_CELL_COUNT])
{
    uint8_t temp_id;

    temp_id = heap[heap_idx_a];
    heap[heap_idx_a] = heap[heap_idx_b];
    heap[heap_idx_b] = temp_id;
    heap_position[heap[heap_idx_a]] = heap_idx_a;
    heap_position[heap[heap_idx_b]] = heap_idx_b;
}
