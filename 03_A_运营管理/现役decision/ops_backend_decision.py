"""运营决策（考核线 A）v2 —— 依据 day0~day2 实测数据的自动调优版本。

make_plan(day, datasets, history, inventory) 在每日开门前调用一次，必须 2 秒内返回 Plan v2。

相对 v1 的四项可解释改进（证据见 evidence/A/A-03_* 与 A-04_diagnosis）：
1. 椅子顶格：椅子不计入 DaySummary 成本，而 queue_wait 在满意度公式中权重 0.3（grace 15min / full 30min）。
   v1 按峰值并发只开 26 张，实测 day0~day2 满意度被排队拉低，故改为 min(布局总座位, chairs_max)。
2. 低需求菜退出菜单：近 3 日销量占比 < 3% 且当日结转库存不足一单用量的菜不再上架。
   实测 braised_eggplant 三天 8/0/2 份（占 1.8%），却持续占用采购资金并积压库存（day2 收市剩 9.4kg）。
3. 短保食材按“昨日实测”收敛：shelf_life_days <= 2 的食材，当日份数取 min（预测份数, 昨日实际份数）×0.95，
   降低隔夜过期损失（day1 因 fish 过期损失 68.4 元；day2 收市仍剩 fish 5.0kg）。
4. 长保食材留 6% 余量：shelf_life_days >= 3 的食材乘 1.06，避免营业末段缺料把顾客推到第二偏好（满意度 −0.75）。

其余口径与 v1 一致：需求按 arrivals.passers_by_per_hour × enter_probability 估算并以服务能力封顶；
有实测后按 6:4 融合实测订单；机器狗 = 峰值出餐速率 × 单趟往返耗时 + 1 只余量。

本文件由 AI 起草（证据编号 AX-01 / AX-02），需本人复核每个参数取值并能在答辩中逐行解释；
复核记录写入 evidence/_ai/ai_usage_log.csv。
"""

import math

# 平均单程配送距离（米）：厨房到各桌 delivery_stop 的经验值，仅用于估算机器狗需求。
AVG_TRIP_ONE_WAY_M = 20.0
# 每位顾客除烹饪与用餐外的进出/落座/等待余量（模拟分钟）。
DWELL_OVERHEAD_MIN = 5.0

# v2 调优参数
MIN_MENU_SHARE = 0.03      # 近 3 日销量占比低于此值且无结转库存的菜不再上架
SHORT_SHELF_DAYS = 2       # 保质期 <= 2 天视为短保，按昨日实测收敛
SHORT_SHELF_FACTOR = 0.95  # 短保收敛系数，抑制隔夜过期
LONG_SHELF_FACTOR = 1.06   # 长保食材余量，防末段缺料
CHAIRS_TOP_UP = True       # 椅子零成本，顶格开启以压低排队惩罚


def _f(x, default=0.0):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def _hourly_entry(arrivals):
    """返回 (按小时的进店人数列表, 峰值小时进店率(人/小时), 可进店窗口分钟)。"""
    hours = arrivals.get("passers_by_per_hour") or []
    open_h = int(_f(arrivals.get("open_hour"), 10))
    last_h = int(_f(arrivals.get("last_entry_hour"), 21))
    p = _f((arrivals.get("entry") or {}).get("enter_probability"), 0.9)
    per_hour = []
    for h in range(open_h, last_h):
        per_hour.append(_f(hours[h]) * p if 0 <= h < len(hours) else 0.0)
    peak = max(per_hour) if per_hour else 0.0
    window_min = max(60.0, (last_h - open_h) * 60.0)
    return per_hour, peak, window_min


def _dwell_minutes(menu):
    st = menu.get("service_times") or {}
    cook = _f(st.get("cook_min"), 10.0)
    dining = _f(st.get("dining_min"), 25.0)
    return cook + dining + DWELL_OVERHEAD_MIN


def _history_profile(history, dish_ids):
    """从 DaySummary 历史中提取：日均订单数、菜品销量占比、最近一日销量。"""
    rows = [h for h in (history or []) if isinstance(h, dict) and _f(h.get("orders")) > 0]
    if not rows:
        return None
    recent = rows[-3:]
    orders = sum(_f(h.get("orders")) for h in recent) / len(recent)
    counts = {d: 0.0 for d in dish_ids}
    for h in recent:
        for k, v in (h.get("dishes_ordered") or {}).items():
            if k in counts:
                counts[k] += _f(v)
    total = sum(counts.values())
    last = rows[-1].get("dishes_ordered") or {}
    last_counts = {d: _f(last.get(d)) for d in dish_ids}
    if total <= 0:
        return {"orders": orders,
                "mix": {d: 1.0 / len(dish_ids) for d in dish_ids},
                "last": last_counts}
    return {"orders": orders,
            "mix": {d: c / total for d, c in counts.items()},
            "last": last_counts}


def make_plan(day, datasets, history, inventory):
    datasets = datasets or {}
    menu = datasets.get("menu") or {}
    ingredients = datasets.get("ingredients") or {}
    arrivals = datasets.get("arrivals") or {}
    simulation = datasets.get("simulation") or {}
    layout = datasets.get("layout") or {}

    dishes = [d for d in (menu.get("dishes") or []) if d.get("id")]
    dish_ids = [d["id"] for d in dishes]
    limits = simulation.get("plan_limits") or {}
    chairs_max = int(_f(limits.get("chairs_max"), 30))
    robots_max = int(_f(limits.get("robots_max"), 10))

    shelf = {}
    integer_qty = {}
    for ing in (ingredients.get("ingredients") or []):
        iid = ing.get("id")
        if iid:
            shelf[iid] = _f(ing.get("shelf_life_days"), 99)
            integer_qty[iid] = bool(ing.get("integer_qty"))

    seats_total = 0
    for t in (layout.get("tables") or []):
        seats_total += int(_f(t.get("seats")))

    dwell = _dwell_minutes(menu)
    per_hour, peak_rate, window_min = _hourly_entry(arrivals)

    # ---- 1. 需求估算 ----
    demand_by_flow = sum(per_hour)
    demand_by_seats = seats_total * window_min / max(dwell, 1.0)
    expected_guests = min(demand_by_flow, demand_by_seats)

    profile = _history_profile(history, dish_ids)
    if profile and day > 0:
        expected_guests = 0.6 * expected_guests + 0.4 * profile["orders"]

    # ---- 2. 椅子 ----
    if CHAIRS_TOP_UP:
        chairs = max(1, min(seats_total or chairs_max, chairs_max))
    else:
        peak_concurrency = peak_rate * dwell / 60.0
        chairs = int(math.ceil(peak_concurrency))
        chairs = max(1, min(chairs, seats_total or chairs_max, chairs_max))

    # ---- 3. 菜单：剔除低需求且无结转的菜，菜单内重归一化份额 ----
    usable = (inventory or {}).get("usable_today") or {}
    dish_by_id = {d["id"]: d for d in dishes}
    menu_available = list(dish_ids)
    if profile and day > 0:
        keep = []
        for d in dish_ids:
            share = profile["mix"].get(d, 0.0)
            if share >= MIN_MENU_SHARE:
                keep.append(d)
                continue
            # 份额过低：只有在结转库存足够支撑一单时才继续上架，否则退出菜单
            enough = True
            for r in (dish_by_id[d].get("recipe") or []):
                if _f(usable.get(r["ingredient"])) < _f(r.get("qty")):
                    enough = False
                    break
            if enough:
                keep.append(d)
        if keep:
            menu_available = keep

    # 在保留菜单内重归一化 mix，保证总份数不因剔菜而缩水
    raw_mix = profile["mix"] if profile else {d: 1.0 / max(len(dish_ids), 1) for d in dish_ids}
    keep_total = sum(raw_mix.get(d, 0.0) for d in menu_available) or 1.0
    mix = {d: raw_mix.get(d, 0.0) / keep_total for d in menu_available}
    plan_qty = {d: expected_guests * mix.get(d, 0.0) for d in menu_available}

    # 短保菜按昨日实测收敛，抑制隔夜过期
    short_dishes = set()
    for d in menu_available:
        if any(shelf.get(r["ingredient"], 99) <= SHORT_SHELF_DAYS for r in (dish_by_id[d].get("recipe") or [])):
            short_dishes.add(d)
    if profile and day > 0:
        for d in short_dishes:
            prev = profile["last"].get(d, 0.0)
            if prev > 0:
                plan_qty[d] = min(plan_qty[d], prev) * SHORT_SHELF_FACTOR

    # ---- 4. 采购 ----
    need_short = {}
    need_long = {}
    for d in menu_available:
        qty = plan_qty.get(d, 0.0)
        for r in (dish_by_id[d].get("recipe") or []):
            iid = r["ingredient"]
            target = need_short if shelf.get(iid, 99) <= SHORT_SHELF_DAYS else need_long
            target[iid] = target.get(iid, 0.0) + _f(r.get("qty")) * qty

    purchase = {}
    for iid in set(list(need_short.keys()) + list(need_long.keys())):
        # 短保食材不留余量（过期即报废），长保食材留 6% 余量
        if iid in need_short:
            gross = need_short[iid]
        else:
            gross = need_long[iid] * LONG_SHELF_FACTOR
        qty = max(0.0, gross - _f(usable.get(iid)))
        if integer_qty.get(iid):
            purchase[iid] = int(math.ceil(qty - 1e-9))
        else:
            purchase[iid] = round(math.ceil(qty * 20.0 - 1e-9) / 20.0, 4)

    # 采购不覆盖的菜从菜单移除，避免顾客点到缺菜（−5 分）
    covered = []
    for d in menu_available:
        ok = True
        for r in (dish_by_id[d].get("recipe") or []):
            if purchase.get(r["ingredient"], 0.0) <= 0 and _f(usable.get(r["ingredient"])) <= 0:
                ok = False
                break
        if ok:
            covered.append(d)
    if covered:
        menu_available = covered

    # ---- 5. 机器狗：峰值出餐速率 × 单趟耗时，留 1 只余量 ----
    fleet = simulation.get("fleet") or {}
    speed = _f(fleet.get("speed_mps"), 1.5) or 1.5
    trip_min = (2.0 * AVG_TRIP_ONE_WAY_M / speed + _f(fleet.get("pickup_s"), 1.5)
                + _f(fleet.get("handoff_s"), 2.0)) / 60.0
    robots = int(math.ceil(peak_rate / 60.0 * trip_min)) + 1
    robots = max(int(_f(limits.get("robots_min"), 1)), min(robots, robots_max))

    return {
        "chairs": chairs,
        "robots": robots,
        "menu_available": menu_available,
        "purchase": purchase,
    }
