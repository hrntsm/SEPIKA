import cvxpy as cp
import numpy as np


def buckling_free_load_factor(cells, length, axial, moments):
    # 曲げ面の座標、各板の進行方向、等価板厚。ウェブのせいとフランジ幅を1とする。
    paths = [
        ([-0.5, -0.5], [-0.5, 0.0], 0.5),
        ([-0.5, 0.5], [-0.5, 0.0], 0.5),
        ([0.5, -0.5], [0.5, 0.0], 0.5),
        ([0.5, 0.5], [0.5, 0.0], 0.5),
        ([-0.5, 0.0], [0.5, 0.0], 1.0),
    ]
    factor = cp.Variable(nonneg=True)
    constraints = []
    plate_flows = []
    end_axial = cp.Constant(np.zeros(2))
    end_moments = cp.Constant(np.zeros((2, 2)))
    section_shear = cp.Constant(np.zeros(2))
    section_torsion = cp.Constant(0.0)
    for start, end, thickness in paths:
        start = np.asarray(start)
        line = np.asarray(end) - start
        segment = np.linalg.norm(line) / cells
        direction = line / np.linalg.norm(line)
        coords = start + np.outer((np.arange(cells) + 0.5) / cells, line)
        stress = cp.Variable((2, cells))
        flow = cp.Variable(cells + 1)
        plate_flows.append(flow)
        constraints.append(
            flow[1:] - flow[:-1]
            == -(thickness * segment / length) * (stress[1] - stress[0])
        )
        for end_no in range(2):
            for edge in (flow[1:], flow[:-1]):
                local = cp.vstack([stress[end_no], (np.sqrt(3) / thickness) * edge])
                constraints.append(cp.norm(local, axis=0) <= 1)
        end_axial += thickness * segment * cp.sum(stress, axis=1)
        end_moments += thickness * segment * stress @ coords
        average_flow = 0.5 * (flow[1:] + flow[:-1])
        section_shear += segment * cp.sum(average_flow) * direction
        torque_arm = coords[:, 0] * direction[1] - coords[:, 1] * direction[0]
        section_torsion += segment * (average_flow @ torque_arm)

    bottom_l, bottom_r, top_l, top_r, web = plate_flows
    constraints.extend([
        *(flow[0] == 0 for flow in (bottom_l, bottom_r, top_l, top_r)),
        web[0] == bottom_l[-1] + bottom_r[-1],
        web[-1] + top_l[-1] + top_r[-1] == 0,
        end_axial == factor * axial * np.ones(2),
        end_moments == factor * moments,
        section_shear == factor * (moments[1] - moments[0]) / length,
        section_torsion == 0,
    ])
    problem = cp.Problem(cp.Maximize(factor), constraints)
    problem.solve(solver="CLARABEL")
    if problem.status not in (cp.OPTIMAL, cp.OPTIMAL_INACCURATE):
        raise RuntimeError(problem.status)
    residual = max(np.max(con.violation()) for con in constraints)
    return factor.value, section_shear.value, residual


if __name__ == "__main__":
    cases = [
        ("強軸片持ち", 1.5, 0.0, [[0.75, 0.0], [0.0, 0.0]]),
        ("弱軸片持ち", 1.5, 0.0, [[0.0, 0.25], [0.0, 0.0]]),
        ("弱軸短片持ち", 0.5, 0.0, [[0.0, 0.25], [0.0, 0.0]]),
        ("二軸片持ち", 1.5, 0.0, [[0.75, 0.15], [0.0, 0.0]]),
        ("二軸で異なる曲げのゼロ点", 1.5, 0.0, [[0.75, 0.15], [-0.15, -0.075]]),
        ("二軸で異なる曲げのゼロ点と圧縮", 1.5, -0.4, [[0.75, 0.15], [-0.15, -0.075]]),
        ("二軸でせん断力ゼロ", 1.5, 0.0, [[0.75, 0.15], [0.75, 0.15]]),
    ]
    for cells in (16, 64, 128):
        for name, length, axial, moments in cases:
            factor, shear, residual = buckling_free_load_factor(
                cells, length, axial, np.asarray(moments)
            )
            print(f"{cells:3d} {name} λ={factor:.7f} Q={shear} 残差={residual:.2e}")
