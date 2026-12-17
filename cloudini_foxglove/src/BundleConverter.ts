import type { ExtensionContext } from "@foxglove/extension";

import { decodeBundle } from "./PointCloudConverter";
import type { PointCloud } from "./Schemas";

type Bundle = {
  version: number;
  entries: { topic: string; layout: PointCloud; mode: number; payload: Uint8Array }[];
};

const defaults = {
  raw: "/livox/lidar",
  cropped: "/lidar/points_cropped",
  filtered: "/lidar/points_filtered",
  body: "/ground_segmentation/raw_points",
  ground: "/lidar/points_ground",
  obstacle: "/lidar/points_obstacle",
  unknown: "/lidar/points_unknown",
};

export function registerBundles(context: ExtensionContext): void {
  // Keep at most one decoded bundle. Several panels may request the same frame.
  let previous: Bundle | undefined;
  let clouds: PointCloud[] = [];
  function read(bundle: Bundle, topic?: string): PointCloud | undefined {
    const index = topic == undefined ? 0 : bundle.entries.findIndex((e) => e.topic === topic);
    if (index < 0 || bundle.entries.length === 0) {
      return undefined;
    }
    if (previous !== bundle) {
      const arrays = decodeBundle(bundle);
      clouds = bundle.entries.map(({ layout }, i) => {
        const data = arrays[i];
        if (data?.length !== layout.row_step * layout.height) {
          throw new Error("Unexpected Cloudini output size");
        }
        return { ...layout, data };
      });
      previous = bundle;
    }
    return clouds[index];
  }

  for (const fromSchemaName of ["cloudini_bundle/msg/Bundle", "cloudini_bundle/Bundle"]) {
    context.registerMessageConverter<Bundle>({
      type: "schema",
      fromSchemaName,
      toSchemaName: "sensor_msgs/msg/PointCloud2",
      converter: (bundle) => read(bundle),
    });
  }

  for (const [name, fallback] of Object.entries(defaults)) {
    const variable = "cloudini_" + name;
    context.registerMessageConverter({
      type: "topic",
      inputTopics: ["/cloudini/bundle"],
      outputTopic: "/cloudini/views/" + name,
      outputSchemaName: "sensor_msgs/msg/PointCloud2",
      watchVariables: [variable],
      create: (variables) => {
        const value = variables[variable];
        const topic = typeof value === "string" ? value : fallback;
        return (event) => {
          const message = event.message as Bundle | undefined;
          if (!Array.isArray(message?.entries)) {
            return undefined;
          }
          return read(message, topic);
        };
      },
    });
  }
}
