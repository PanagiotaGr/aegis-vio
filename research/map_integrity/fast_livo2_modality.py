"""Select the native FAST-LIVO2 modality without modifying estimator code."""
import argparse
from pathlib import Path


def configure(source, mode):
    if mode not in ("livo", "lio"):
        raise ValueError("Unsupported native modality")
    required = ('img_en: 1', 'lidar_en: 1', 'imu_en: true', 'seq_name: "eee_01"')
    for key in required:
        if sum(line.strip() == key for line in source.splitlines()) != 1:
            raise ValueError(f"Unexpected upstream configuration: {key}")
    text = source.replace('seq_name: "eee_01"', f'seq_name: "eee_03_{mode}"')
    if mode == "lio":
        text = text.replace("img_en: 1", "img_en: 0")
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--mode", choices=("livo", "lio"), required=True)
    args = parser.parse_args()
    args.config.write_text(configure(args.config.read_text(), args.mode))


if __name__ == "__main__":
    main()
