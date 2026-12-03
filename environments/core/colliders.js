import * as T from 'three';

function clamp(v, min, max) {
  return Math.max(min, Math.min(max, v));
}

function closestPointOnSegment2D(px, pz, ax, az, bx, bz) {
  const abx = bx - ax;
  const abz = bz - az;
  const lenSq = abx * abx + abz * abz;
  if (lenSq < 1e-9) return { x: ax, z: az, t: 0 };
  const t = clamp(((px - ax) * abx + (pz - az) * abz) / lenSq, 0, 1);
  return { x: ax + abx * t, z: az + abz * t, t };
}

function closestPointOnSegment3D(px, py, pz, ax, ay, az, bx, by, bz) {
  const abx = bx - ax;
  const aby = by - ay;
  const abz = bz - az;
  const lenSq = abx * abx + aby * aby + abz * abz;
  if (lenSq < 1e-9) return { x: ax, y: ay, z: az };
  const t = clamp(((px - ax) * abx + (py - ay) * aby + (pz - az) * abz) / lenSq, 0, 1);
  return { x: ax + abx * t, y: ay + aby * t, z: az + abz * t };
}

export function pointToObstacleDistance2D(x, z, obs) {
  const col = obs?.collider;
  if (!col) {
    const dx = Math.max(obs.minX - x, 0, x - obs.maxX);
    const dz = Math.max(obs.minZ - z, 0, z - obs.maxZ);
    return Math.hypot(dx, dz);
  }

  switch (col.type) {
    case 'cylinder':
    case 'sphere': {
      const dist = Math.hypot(x - col.x, z - col.z) - col.radius;
      return Math.max(0, dist);
    }
    case 'capsule': {
      const cp = closestPointOnSegment2D(x, z, col.ax, col.az, col.bx, col.bz);
      const dist = Math.hypot(x - cp.x, z - cp.z) - col.radius;
      return Math.max(0, dist);
    }
    case 'obb': {
      const dx = x - col.x;
      const dz = z - col.z;
      // Rotate world offset into OBB local frame (rotation Y by ry: localX = dx*cos - dz*sin, localZ = dx*sin + dz*cos)
      const lx = dx * col.cosY - dz * col.sinY;
      const lz = dx * col.sinY + dz * col.cosY;
      const ox = Math.max(0, Math.abs(lx) - col.hx);
      const oz = Math.max(0, Math.abs(lz) - col.hz);
      return Math.hypot(ox, oz);
    }
    default: {
      const dx = Math.max(obs.minX - x, 0, x - obs.maxX);
      const dz = Math.max(obs.minZ - z, 0, z - obs.maxZ);
      return Math.hypot(dx, dz);
    }
  }
}

export function isPointInsideObstacle2D(x, z, obs) {
  return pointToObstacleDistance2D(x, z, obs) <= 1e-6;
}

export function pushOutOfObstacle2D(x, z, obs, margin) {
  const col = obs?.collider;
  if (!col) {
    const minX = obs.minX - margin;
    const maxX = obs.maxX + margin;
    const minZ = obs.minZ - margin;
    const maxZ = obs.maxZ + margin;
    if (x <= minX || x >= maxX || z <= minZ || z >= maxZ) {
      return { x, z, pushed: false };
    }
    const dLeft = x - minX;
    const dRight = maxX - x;
    const dBack = z - minZ;
    const dFront = maxZ - z;
    const minD = Math.min(dLeft, dRight, dBack, dFront);
    if (minD === dLeft) return { x: minX, z, pushed: true };
    if (minD === dRight) return { x: maxX, z, pushed: true };
    if (minD === dBack) return { x, z: minZ, pushed: true };
    return { x, z: maxZ, pushed: true };
  }

  switch (col.type) {
    case 'cylinder':
    case 'sphere': {
      const targetR = col.radius + margin;
      const dx = x - col.x;
      const dz = z - col.z;
      const d = Math.hypot(dx, dz);
      if (d >= targetR) return { x, z, pushed: false };
      const nx = d > 1e-6 ? dx / d : 1;
      const nz = d > 1e-6 ? dz / d : 0;
      return { x: col.x + nx * targetR, z: col.z + nz * targetR, pushed: true };
    }
    case 'capsule': {
      const targetR = col.radius + margin;
      const cp = closestPointOnSegment2D(x, z, col.ax, col.az, col.bx, col.bz);
      const dx = x - cp.x;
      const dz = z - cp.z;
      const d = Math.hypot(dx, dz);
      if (d >= targetR) return { x, z, pushed: false };
      let nx, nz;
      if (d > 1e-6) {
        nx = dx / d;
        nz = dz / d;
      } else {
        const sdx = col.bx - col.ax;
        const sdz = col.bz - col.az;
        const sLen = Math.hypot(sdx, sdz) || 1;
        nx = -sdz / sLen;
        nz = sdx / sLen;
      }
      return { x: cp.x + nx * targetR, z: cp.z + nz * targetR, pushed: true };
    }
    case 'obb': {
      const dx = x - col.x;
      const dz = z - col.z;
      const lx = dx * col.cosY - dz * col.sinY;
      const lz = dx * col.sinY + dz * col.cosY;
      const limX = col.hx + margin;
      const limZ = col.hz + margin;
      if (Math.abs(lx) >= limX || Math.abs(lz) >= limZ) {
        return { x, z, pushed: false };
      }
      const penX = limX - Math.abs(lx);
      const penZ = limZ - Math.abs(lz);
      let nlx = lx;
      let nlz = lz;
      if (penX < penZ) {
        nlx = lx >= 0 ? limX : -limX;
      } else {
        nlz = lz >= 0 ? limZ : -limZ;
      }
      // Rotate back to world frame: wx = lx*cos + lz*sin, wz = -lx*sin + lz*cos
      return {
        x: col.x + nlx * col.cosY + nlz * col.sinY,
        z: col.z - nlx * col.sinY + nlz * col.cosY,
        pushed: true,
      };
    }
    default:
      return { x, z, pushed: false };
  }
}

export function sphereDistanceToObstacle3D(center, sphereRadius, obs) {
  const col = obs?.collider;
  if (!col) {
    const cx = clamp(center.x, obs.box.min.x, obs.box.max.x);
    const cy = clamp(center.y, obs.box.min.y, obs.box.max.y);
    const cz = clamp(center.z, obs.box.min.z, obs.box.max.z);
    const d = Math.hypot(center.x - cx, center.y - cy, center.z - cz);
    const pen = d < sphereRadius ? sphereRadius - d : 0;
    return { penetration: pen, clearance: d - sphereRadius };
  }

  switch (col.type) {
    case 'sphere': {
      const d = Math.hypot(center.x - col.x, center.y - col.y, center.z - col.z) - col.radius;
      const pen = d < sphereRadius ? sphereRadius - d : 0;
      return { penetration: pen, clearance: d - sphereRadius };
    }
    case 'cylinder': {
      const horizD = Math.max(0, Math.hypot(center.x - col.x, center.z - col.z) - col.radius);
      const cy = clamp(center.y, col.minY, col.maxY);
      const vertD = Math.abs(center.y - cy);
      const d = Math.hypot(horizD, vertD);
      const pen = d < sphereRadius ? sphereRadius - d : 0;
      return { penetration: pen, clearance: d - sphereRadius };
    }
    case 'capsule': {
      const cp = closestPointOnSegment3D(
        center.x, center.y, center.z,
        col.ax, col.ay, col.az,
        col.bx, col.by, col.bz,
      );
      const d = Math.max(0, Math.hypot(center.x - cp.x, center.y - cp.y, center.z - cp.z) - col.radius);
      const pen = d < sphereRadius ? sphereRadius - d : 0;
      return { penetration: pen, clearance: d - sphereRadius };
    }
    case 'obb': {
      const dx = center.x - col.x;
      const dy = center.y - col.y;
      const dz = center.z - col.z;
      const lx = dx * col.cosY - dz * col.sinY;
      const lz = dx * col.sinY + dz * col.cosY;
      const cx = clamp(lx, -col.hx, col.hx);
      const cy = clamp(dy, -col.hy, col.hy);
      const cz = clamp(lz, -col.hz, col.hz);
      const d = Math.hypot(lx - cx, dy - cy, lz - cz);
      const pen = d < sphereRadius ? sphereRadius - d : 0;
      return { penetration: pen, clearance: d - sphereRadius };
    }
    default: {
      const cx = clamp(center.x, obs.box.min.x, obs.box.max.x);
      const cy = clamp(center.y, obs.box.min.y, obs.box.max.y);
      const cz = clamp(center.z, obs.box.min.z, obs.box.max.z);
      const d = Math.hypot(center.x - cx, center.y - cy, center.z - cz);
      const pen = d < sphereRadius ? sphereRadius - d : 0;
      return { penetration: pen, clearance: d - sphereRadius };
    }
  }
}

export function createObbCollider(x, y, z, hx, hy, hz, ry = 0) {
  return {
    type: 'obb',
    x,
    y,
    z,
    hx,
    hy,
    hz,
    ry,
    cosY: Math.cos(ry),
    sinY: Math.sin(ry),
  };
}

export function makeBox3FromCollider(col) {
  switch (col.type) {
    case 'sphere':
      return new T.Box3(
        new T.Vector3(col.x - col.radius, col.y - col.radius, col.z - col.radius),
        new T.Vector3(col.x + col.radius, col.y + col.radius, col.z + col.radius),
      );
    case 'cylinder':
      return new T.Box3(
        new T.Vector3(col.x - col.radius, col.minY, col.z - col.radius),
        new T.Vector3(col.x + col.radius, col.maxY, col.z + col.radius),
      );
    case 'capsule':
      return new T.Box3(
        new T.Vector3(
          Math.min(col.ax, col.bx) - col.radius,
          Math.min(col.ay, col.by) - col.radius,
          Math.min(col.az, col.bz) - col.radius,
        ),
        new T.Vector3(
          Math.max(col.ax, col.bx) + col.radius,
          Math.max(col.ay, col.by) + col.radius,
          Math.max(col.az, col.bz) + col.radius,
        ),
      );
    case 'obb': {
      const ex = Math.abs(col.cosY) * col.hx + Math.abs(col.sinY) * col.hz;
      const ez = Math.abs(col.sinY) * col.hx + Math.abs(col.cosY) * col.hz;
      return new T.Box3(
        new T.Vector3(col.x - ex, col.y - col.hy, col.z - ez),
        new T.Vector3(col.x + ex, col.y + col.hy, col.z + ez),
      );
    }
    default:
      return new T.Box3();
  }
}
