#!/usr/bin/env python3

"""Crazyflie 2.1 Brushless 首次 NOKOV 低高度飞行测试（历史入口）。"""

from crazyflie_py import Crazyswarm


ROBOT_NAME = "nokov1"
TAKEOFF_HEIGHT_M = 0.30
TAKEOFF_DURATION_S = 3.0
HOVER_DURATION_S = 5.0
LAND_HEIGHT_M = 0.05
LAND_DURATION_S = 3.0


def main() -> None:
    swarm = Crazyswarm()
    time_helper = swarm.timeHelper

    cf = swarm.allcfs.crazyfliesByName.get(ROBOT_NAME)
    if cf is None:
        available = list(swarm.allcfs.crazyfliesByName.keys())
        raise RuntimeError(
            f"未找到机器人 {ROBOT_NAME!r}，当前可用机器人：{available}"
        )

    armed = False

    try:
        print(f"[1/5] Arm {ROBOT_NAME}")
        cf.arm(True)
        armed = True
        time_helper.sleep(2.0)

        print(f"[2/5] 起飞至 {TAKEOFF_HEIGHT_M:.2f} m")
        cf.takeoff(
            targetHeight=TAKEOFF_HEIGHT_M,
            duration=TAKEOFF_DURATION_S,
        )
        time_helper.sleep(TAKEOFF_DURATION_S)

        print(f"[3/5] 悬停 {HOVER_DURATION_S:.1f} s")
        time_helper.sleep(HOVER_DURATION_S)

        print("[4/5] 降落")
        cf.land(
            targetHeight=LAND_HEIGHT_M,
            duration=LAND_DURATION_S,
        )
        time_helper.sleep(LAND_DURATION_S + 1.0)

        print("[5/5] Disarm")
        cf.arm(False)
        armed = False
        time_helper.sleep(1.0)

        print("首次飞行流程完成")

    except KeyboardInterrupt:
        print("\n检测到 Ctrl-C，尝试正常降落")

        if armed:
            cf.land(
                targetHeight=LAND_HEIGHT_M,
                duration=LAND_DURATION_S,
            )
            time_helper.sleep(LAND_DURATION_S + 1.0)
            cf.arm(False)

        raise

    except Exception:
        print("脚本异常，尝试降落并 Disarm")

        if armed:
            try:
                cf.land(
                    targetHeight=LAND_HEIGHT_M,
                    duration=LAND_DURATION_S,
                )
                time_helper.sleep(LAND_DURATION_S + 1.0)
                cf.arm(False)
            except Exception as recovery_error:
                print(f"自动恢复失败：{recovery_error}")

        raise


if __name__ == "__main__":
    main()
