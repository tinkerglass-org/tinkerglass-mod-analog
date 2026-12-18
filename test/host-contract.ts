// SPDX-License-Identifier: AGPL-3.0-or-later
import { readFileSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import { genModHeader } from "../../../host/cli/src/gen.ts";

// These fixtures exercise G3-only features. Keep the active build's generated
// contract intact when the last build targeted N3.
export function g3Contract(bin: string): string {
  const path = join(bin, "zv902.h");
  const contract = JSON.parse(readFileSync(new URL("../contract.json", import.meta.url), "utf8"));
  writeFileSync(path, genModHeader("analog", contract, "zv902"));
  return path;
}
