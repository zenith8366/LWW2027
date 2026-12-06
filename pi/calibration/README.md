# calibration/ 标定文件

本目录放**两类**标定，文件名必须带相机 SN 与日期（见《内部规范》§1.3）：

| 文件 | 内容 | 生成工具 | 谁用 |
|---|---|---|---|
| `front.yaml` / `rear.yaml` | 内参 `camera_matrix`、畸变 `dist_coeffs` | `tools/calibrate_intrinsics.py`（棋盘格） | `preprocess/undistort.py` |
| `front_homography.yaml` / `rear_homography.yaml` | 3×3 单应性（像素→场地）、`plane_z_mm`、`residual_rms_mm` | `tools/calibrate_homography.py`（场地四角或 5 点） | `geometry.load_homography()` |

## 为什么是 17 mm

棋子上表面高出地面 17 mm（PDF 附件1）。单应性把**这个平面**映射到场地平面，
所以标定时的靶标必须抬到同样高度——直接贴地标定会让远处棋子产生
约 `17 mm × 俯角余切` 的系统性偏移，1.5 m 外能有十几毫米。

## 判据

- 内参：重投影 RMS < 0.8 px
- 单应性：5 点残差 RMS < 5 mm，最大单点 < 8 mm
- 每次改动相机支架 / 碰撞 / 换镜头后**必须重标**，文件名里的日期随手改

## 占地

`*.yaml` 都提交进仓库（不是大文件），但不要提交 `__pycache__`。
