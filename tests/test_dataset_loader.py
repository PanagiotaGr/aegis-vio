from pathlib import Path

import pytest

from src.dataset_loader import EuRoCDatasetLoader


def test_dataset_loader_raises_for_missing_path(tmp_path: Path):
    missing = tmp_path / "missing_sequence"
    try:
        EuRoCDatasetLoader(missing)
    except FileNotFoundError:
        assert True
    else:
        assert False


def make_sequence(root: Path, *, include_cam1=True, include_ground_truth=True) -> Path:
    mav0 = root / "mav0"
    (mav0 / "cam0" / "data").mkdir(parents=True)
    (mav0 / "cam0" / "data.csv").write_text(
        "#timestamp [ns],filename\n100,image0.png\n200,image1.png\n",
        encoding="utf-8",
    )
    if include_cam1:
        (mav0 / "cam1" / "data").mkdir(parents=True)
        (mav0 / "cam1" / "data.csv").write_text(
            "300,right0.png\n",
            encoding="utf-8",
        )
    (mav0 / "imu0").mkdir(parents=True)
    (mav0 / "imu0" / "data.csv").write_text(
        "#timestamp,wx,wy,wz,ax,ay,az\n400,1,2,3,4,5,6\n",
        encoding="utf-8",
    )
    if include_ground_truth:
        (mav0 / "state_groundtruth_estimate0").mkdir(parents=True)
        row = ",".join(str(value) for value in range(17))
        (mav0 / "state_groundtruth_estimate0" / "data.csv").write_text(
            f"{row}\n",
            encoding="utf-8",
        )
    return root


def test_dataset_loader_reads_camera_imu_ground_truth_and_summary(tmp_path: Path):
    sequence = make_sequence(tmp_path / "sequence")
    loader = EuRoCDatasetLoader(sequence)

    cam0 = loader.load_camera_csv()
    assert list(cam0.columns) == ["timestamp_ns", "filename", "image_path"]
    assert cam0["timestamp_ns"].tolist() == [100, 200]
    assert cam0.loc[0, "image_path"] == sequence / "mav0/cam0/data/image0.png"

    imu = loader.load_imu()
    assert list(imu.columns) == ["timestamp_ns", "w_x", "w_y", "w_z", "a_x", "a_y", "a_z"]
    assert imu.iloc[0]["a_z"] == 6

    ground_truth = loader.load_ground_truth()
    assert ground_truth is not None
    assert list(ground_truth.columns)[-3:] == ["b_a_x", "b_a_y", "b_a_z"]
    assert ground_truth.iloc[0]["q_w"] == 4

    assert loader.summary().cam0_frames == 2
    assert loader.summary().cam1_frames == 1
    assert loader.summary().imu_packets == 1
    assert loader.summary().has_ground_truth


def test_dataset_loader_handles_optional_cam1_and_ground_truth(tmp_path: Path):
    loader = EuRoCDatasetLoader(make_sequence(
        tmp_path / "sequence", include_cam1=False, include_ground_truth=False
    ))
    assert loader.load_ground_truth() is None
    summary = loader.summary()
    assert summary.cam1_frames == 0
    assert not summary.has_ground_truth


def test_dataset_loader_reports_missing_sensor_files(tmp_path: Path):
    sequence = make_sequence(tmp_path / "sequence")
    loader = EuRoCDatasetLoader(sequence)
    (sequence / "mav0/cam0/data.csv").unlink()
    with pytest.raises(FileNotFoundError, match="camera CSV"):
        loader.load_camera_csv()

    (sequence / "mav0/imu0/data.csv").unlink()
    with pytest.raises(FileNotFoundError, match="IMU CSV"):
        loader.load_imu()
