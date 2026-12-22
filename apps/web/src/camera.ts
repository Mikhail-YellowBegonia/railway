import type { Vec3 } from "@railway/core";

export type ViewMode = "2D" | "3D";

export interface ScreenPoint {
  readonly x: number;
  readonly y: number;
  readonly visible: boolean;
}

export class ViewportCamera {
  mode: ViewMode = "2D";

  // 2D orthographic state (world center + pixels per meter)
  centerX = 110;
  centerY = 10;
  pixelsPerMeter = 2.4;

  // 3D orbit camera state
  target: Vec3 = { x: 110, y: 10, z: 4 };
  yaw = -0.55;
  pitch = 0.52;
  distance = 280;

  project(p: Vec3, width: number, height: number): ScreenPoint {
    if (this.mode === "2D") {
      return {
        x: width / 2 + (p.x - this.centerX) * this.pixelsPerMeter,
        y: height / 2 - (p.y - this.centerY) * this.pixelsPerMeter,
        visible: true,
      };
    }

    // Orbit camera position in Z-up world coordinates
    const cosPitch = Math.cos(this.pitch);
    const sinPitch = Math.sin(this.pitch);
    const cosYaw = Math.cos(this.yaw);
    const sinYaw = Math.sin(this.yaw);

    const eyeX = this.target.x + this.distance * cosPitch * sinYaw;
    const eyeY = this.target.y - this.distance * cosPitch * cosYaw;
    const eyeZ = this.target.z + this.distance * sinPitch;

    // Camera basis (forward, right, up)
    const fx = this.target.x - eyeX;
    const fy = this.target.y - eyeY;
    const fz = this.target.z - eyeZ;
    const fLen = Math.hypot(fx, fy, fz) || 1;
    const fwdX = fx / fLen;
    const fwdY = fy / fLen;
    const fwdZ = fz / fLen;

    // right = normalize(fwd x worldUp(0,0,1))
    const rx = fwdY;
    const ry = -fwdX;
    const rLen = Math.hypot(rx, ry) || 1;
    const rightX = rx / rLen;
    const rightY = ry / rLen;

    // up = right x fwd
    const upX = rightY * fwdZ;
    const upY = -rightX * fwdZ;
    const upZ = rightX * fwdY - rightY * fwdX;

    const dx = p.x - eyeX;
    const dy = p.y - eyeY;
    const dz = p.z - eyeZ;

    const camX = dx * rightX + dy * rightY;
    const camY = dx * upX + dy * upY + dz * upZ;
    const camZ = dx * fwdX + dy * fwdY + dz * fwdZ;

    if (camZ <= 1.0) {
      return { x: 0, y: 0, visible: false };
    }

    const focal = Math.min(width, height) * 0.9;
    return {
      x: width / 2 + (camX / camZ) * focal,
      y: height / 2 - (camY / camZ) * focal,
      visible: true,
    };
  }

  drag(dx: number, dy: number): void {
    if (this.mode === "2D") {
      this.centerX -= dx / this.pixelsPerMeter;
      this.centerY += dy / this.pixelsPerMeter;
    } else {
      this.yaw += dx * 0.008;
      this.pitch = Math.max(0.08, Math.min(1.48, this.pitch + dy * 0.008));
    }
  }

  zoom(deltaY: number): void {
    const factor = deltaY > 0 ? 0.9 : 1.11;
    if (this.mode === "2D") {
      this.pixelsPerMeter = Math.max(0.4, Math.min(20, this.pixelsPerMeter * factor));
    } else {
      this.distance = Math.max(40, Math.min(1200, this.distance / factor));
    }
  }
}
