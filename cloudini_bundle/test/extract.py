"""Extract complete little-endian ROS 2 PointCloud2 groups for roundtrip."""
import argparse
from collections import OrderedDict
from pathlib import Path
from mcap.reader import make_reader

SIX = ["/livox/lidar", "/lidar/points_cropped", "/lidar/points_filtered",
       "/ground_segmentation/raw_points", "/lidar/points_ground", "/lidar/points_obstacle"]
OBB = [SIX[0], *SIX[-2:], "/lidar/points_unknown"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    layout = parser.add_mutually_exclusive_group()
    layout.add_argument("--obb", action="store_true")
    layout.add_argument("--livox-six", action="store_true", help="Raw, cropped, filtered, ground, obstacle, unknown")
    parser.add_argument("--limit", type=int, default=50)
    args = parser.parse_args()
    topics = OBB if args.obb else SIX
    if args.livox_six:
        topics = SIX[:3] + OBB[1:]
    args.output.mkdir()
    pending = OrderedDict()
    count = 0
    with args.bag.open("rb") as source:
        for schema, channel, msg in make_reader(source).iter_messages(topics=topics):
            if (schema.name != "sensor_msgs/msg/PointCloud2" or
                    channel.message_encoding != "cdr" or msg.data[:2] != b"\x00\x01"):
                raise ValueError(f"Expected little-endian PointCloud2 CDR on {channel.topic}")
            stamp = msg.data[4:12]
            group = pending.setdefault(stamp, {})
            group[channel.topic] = msg.data
            if len(group) == len(topics):
                for i, name in enumerate(topics):
                    (args.output / f"{count:06d}_{i}.cdr").write_bytes(group[name])
                del pending[stamp]
                count += 1
                if count >= args.limit:
                    break
            if len(pending) > 32:
                pending.popitem(last=False)
    print(f"Extracted {count} complete groups, excluding unmatched messages")
    if not count:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
