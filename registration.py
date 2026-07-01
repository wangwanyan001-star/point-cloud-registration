"""
Point Cloud Registration: FARO TLS + GeoSLAM Zeb Horizon
Pipeline: Centroid Pre-alignment → Multi-scale Point-to-Plane ICP → C2C Evaluation
"""

import numpy as np
import open3d as o3d
import laspy
import matplotlib
import matplotlib.pyplot as plt
import argparse
import sys

matplotlib.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'DejaVu Sans']
matplotlib.rcParams['axes.unicode_minus'] = False


def load_las_as_o3d(path: str) -> o3d.geometry.PointCloud:
    las = laspy.read(path)
    points = np.vstack((las.x, las.y, las.z)).T
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    if hasattr(las, 'red') and hasattr(las, 'green') and hasattr(las, 'blue'):
        colors = np.vstack((las.red, las.green, las.blue)).T / 65535.0
        pcd.colors = o3d.utility.Vector3dVector(colors)
    return pcd


def centroid_prealign(source: o3d.geometry.PointCloud,
                      target: o3d.geometry.PointCloud):
    """
    Translate source centroid to match target centroid.
    Required when TLS and mobile scanner use different local coordinate origins
    (e.g. ~27 m Z-axis offset between FARO TLS and Zeb Horizon in this dataset).
    """
    translation = target.get_center() - source.get_center()
    aligned = o3d.geometry.PointCloud(source)
    aligned.translate(translation)
    print(f"Centroid pre-alignment: translation = {translation}")
    return aligned, translation


def preprocess(pcd: o3d.geometry.PointCloud,
               voxel_size: float) -> o3d.geometry.PointCloud:
    down = pcd.voxel_down_sample(voxel_size)
    down.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_size * 2, max_nn=30))
    return down


def register(source: o3d.geometry.PointCloud,
             target: o3d.geometry.PointCloud,
             voxel_size: float = 0.05):
    """
    Multi-scale Point-to-Plane ICP registration.
    Coarse pass (0.3 m threshold) → Fine pass (voxel_size threshold).
    """
    source_down = preprocess(source, voxel_size)
    target_down = preprocess(target, voxel_size)

    print(f"Downsampled: source {len(source_down.points):,} pts, "
          f"target {len(target_down.points):,} pts")

    icp_p2pl = o3d.pipelines.registration.TransformationEstimationPointToPlane()

    result_coarse = o3d.pipelines.registration.registration_icp(
        source_down, target_down, 0.3, np.identity(4), icp_p2pl)
    print(f"Coarse ICP  fitness={result_coarse.fitness:.4f}  "
          f"inlier_rmse={result_coarse.inlier_rmse * 100:.2f} cm")

    result_fine = o3d.pipelines.registration.registration_icp(
        source_down, target_down, voxel_size, result_coarse.transformation, icp_p2pl)
    print(f"Fine ICP    fitness={result_fine.fitness:.4f}  "
          f"inlier_rmse={result_fine.inlier_rmse * 100:.2f} cm")

    return result_fine


def evaluate(source: o3d.geometry.PointCloud,
             target: o3d.geometry.PointCloud,
             transformation: np.ndarray,
             threshold_cm: float = 3.4,
             save_fig: str = "c2c_histogram.png"):
    """Cloud-to-Cloud distance analysis."""
    src_t = o3d.geometry.PointCloud(source)
    src_t.transform(transformation)
    distances = np.asarray(src_t.compute_point_cloud_distance(target)) * 100  # → cm

    mean_cm = distances.mean()
    rmse_cm = np.sqrt((distances ** 2).mean())
    pct = (distances <= threshold_cm).mean() * 100

    print(f"\n── C2C Distance Analysis ──────────────────")
    print(f"  Mean distance : {mean_cm:.2f} cm")
    print(f"  RMSE          : {rmse_cm:.2f} cm")
    print(f"  ≤ {threshold_cm} cm       : {pct:.1f}%")
    print(f"────────────────────────────────────────────")

    plt.figure(figsize=(8, 5))
    plt.hist(distances, bins=100, range=(0, 10), color='steelblue', edgecolor='white')
    plt.axvline(threshold_cm, color='red', linestyle='--',
                label=f'Threshold {threshold_cm} cm')
    plt.xlabel('Cloud-to-Cloud Distance (cm)')
    plt.ylabel('Point Count')
    plt.title('C2C Registration Error Distribution')
    plt.legend()
    plt.tight_layout()
    plt.savefig(save_fig, dpi=150)
    print(f"Histogram saved → {save_fig}")
    plt.show()

    return mean_cm, rmse_cm, pct


def main():
    parser = argparse.ArgumentParser(
        description="Point cloud registration: TLS source → Zeb target")
    parser.add_argument("--source", default="data/tls.las",
                        help="Path to source .las/.laz (TLS)")
    parser.add_argument("--target", default="data/zeb.laz",
                        help="Path to target .las/.laz (Zeb)")
    parser.add_argument("--voxel-size", type=float, default=0.05,
                        help="Voxel size in metres (default: 0.05)")
    parser.add_argument("--threshold", type=float, default=3.4,
                        help="C2C acceptance threshold in cm (default: 3.4)")
    parser.add_argument("--no-vis", action="store_true",
                        help="Skip 3D visualisation (useful on headless machines)")
    args = parser.parse_args()

    print(f"Loading source: {args.source}")
    source = load_las_as_o3d(args.source)
    print(f"  {len(source.points):,} points")

    print(f"Loading target: {args.target}")
    target = load_las_as_o3d(args.target)
    print(f"  {len(target.points):,} points")

    source_aligned, _ = centroid_prealign(source, target)

    result = register(source_aligned, target, voxel_size=args.voxel_size)

    evaluate(source_aligned, target, result.transformation,
             threshold_cm=args.threshold)

    if not args.no_vis:
        print("\nOpening visualisation window (press Q to close)...")
        src_vis = o3d.geometry.PointCloud(source_aligned)
        src_vis.transform(result.transformation)
        src_vis.paint_uniform_color([1, 0.706, 0])
        tgt_vis = o3d.geometry.PointCloud(target)
        tgt_vis.paint_uniform_color([0, 0.651, 0.929])
        o3d.visualization.draw_geometries([src_vis, tgt_vis])


if __name__ == "__main__":
    main()
