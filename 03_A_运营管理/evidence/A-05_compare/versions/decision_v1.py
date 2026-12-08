"""运营决策（考核线 A）v1 —— day0~day2 实际生效的基线版本。

说明：本文件为 A-05 方案对比的基线臂存档，逻辑与 2026-12-05 首次实现一致，
仅把客流字段名按数据集实际键名修订为 arrivals.passers_by_per_hour。
用 day0/day1 的 history 复算 day2 的 Plan 应得到 chairs=26、robots=2、6 道菜全开，
与 run 93e0dfece6c74dccbd99ed20c41fccc4 的实际回执一致（见 evidence/A/A-05_compare/baseline_replay_day2.json）。

1. 需求：passers_by_per_hour × enter_probability 估算进店客流，用服务能力上限封顶。
2. 椅子：峰值小时进店率 × 顾客占用时长 = 峰值并发，取最小值不顶格。
3. 菜单与采购：菜单全开；份数按历史 dishes_ordered 比例；食材需求扣减 usable_today 后向上取 0.05kg。
4. 机器狗：峰值出餐速率 × 单趟往返耗时，ceil 后再留 1 只余量。
"""

import math

AVG_TRIP_ONE_WAY_M = 20.0
DWELL_OVERHEAD_MIN = 5.0


def _f(x, default=0.0):
    try:
        v = float(x)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def _hourly_entry(arrivals):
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
    return _f(st.get("cook_min"), 10.0) + _f(st.get("dining_min"), 25.0) + DWELL_OVERHEAD_MIN


def _history_profile(history, dish_ids):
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
    if total <= 0:
        return {"orders": orders, "mix": {d: 1.0 / len(dish_ids) for d in dish_ids}}
    return {"orders": orders, "mix": {d: c / total for d, c in counts.items()}}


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

    seats_total = 0
    for t in (layout.get("tables") or []):
        seats_total += int(_f(t.get("seats")))

    dwell = _dwell_minutes(menu)
    per_hour, peak_rate, window_min = _hourly_entry(arrivals)

    demand_by_flow = sum(per_hour)
    demand_by_seats = seats_total * window_min / max(dwell, 1.0)
    expected_guests = min(demand_by_flow, demand_by_seats)

    profile = _history_profile(history, dish_ids)
    if profile and day > 0:
        expected_guests = 0.6 * expected_guests + 0.4 * profile["orders"]

    peak_concurrency = peak_rate * dwell / 60.0
    chairs = int(math.ceil(peak_concurrency))
    chairs = max(1, min(chairs, seats_total or chairs_max, chairs_max))

    menu_available = list(dish_ids)
    mix = profile["mix"] if profile else {d: 1.0 / max(len(dish_ids), 1) for d in dish_ids}
    plan_qty = {d: expected_guests * mix.get(d, 0.0) for d in dish_ids}

    need = {}
    for dish in dishes:
        qty = plan_qty.get(dish["id"], 0.0)
        for r in (dish.get("recipe") or []):
            need[r["ingredient"]] = need.get(r["ingredient"], 0.0) + _f(r.get("qty")) * qty

    usable = (inventory or {}).get("usable_today") or {}
    purchase = {}
    for ing in (ingredients.get("ingredients") or []):
        iid = ing.get("id")
        if not iid:
            continue
        qty = max(0.0, need.get(iid, 0.0) - _f(usable.get(iid)))
        if ing.get("integer_qty"):
            purchase[iid] = int(math.ceil(qty - 1e-9))
        else:
            purchase[iid] = round(math.ceil(qty * 20.0 - 1e-9) / 20.0, 4)

    covered = []
    for dish in dishes:
        ok = True
        for r in (dish.get("recipe") or []):
            if purchase.get(r["ingredient"], 0.0) <= 0 and _f(usable.get(r["ingredient"])) <= 0:
                ok = False
                break
        if ok:
            covered.append(dish["id"])
    if covered:
        menu_available = covered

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
