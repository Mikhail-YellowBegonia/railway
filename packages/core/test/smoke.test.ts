import { describe, expect, it } from "vitest";
import { formatHexId } from "../src/index.js";

describe("@railway/core baseline", () => {
  it("formats domain IDs as 4-digit uppercase hex", () => {
    expect(formatHexId(1)).toBe("0001");
    expect(formatHexId(26)).toBe("001A");
    expect(formatHexId(0xffff)).toBe("FFFF");
    expect(formatHexId(0x10000)).toBe("10000");
  });
});
