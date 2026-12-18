// SPDX-License-Identifier: AGPL-3.0-or-later
import { readFileSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { genModHeader } from "../../../host/cli/src/gen.ts";

// These fixtures exercise G3-only features. Keep the active build's generated
// contract intact when the last build targeted N3.
export function g3Contract(bin: string): string {
  const path = join(bin, "zv902.h");
  const contract = JSON.parse(readFileSync(new URL("../contract.json", import.meta.url), "utf8"));
  // The pinned host generator accepts only scalar or array values.
  for (const block of Object.values(contract) as Record<string, unknown>[]) {
    if (!block || typeof block !== "object") continue;
    for (const [key, value] of Object.entries(block)) {
      if (value && typeof value === "object" && "zv902" in value) block[key] = value.zv902;
    }
  }
  writeFileSync(path, genModHeader("analog", contract));
  return path;
}
