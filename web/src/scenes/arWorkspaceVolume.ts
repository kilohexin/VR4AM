import {BufferGeometry, Float32BufferAttribute, ShapeUtils, Vector2} from 'three';

interface SweepBounds {
  readonly min_m: readonly number[];
  readonly max_m: readonly number[];
  readonly sweep_xy_m?: readonly (readonly number[])[];
}

function clipFace(polygon: Vector2[], axis: 'x'|'y', limit: number, sign: number): Vector2[] {
  const clipped: Vector2[] = [];
  let previous = polygon.at(-1);
  if (!previous) return clipped;
  for (const point of polygon) {
    const before = sign * (previous[axis] - limit);
    const after = sign * (point[axis] - limit);
    if ((before < 0) !== (after < 0)) {
      const intersection = previous.clone().lerp(point, before / (before - after));
      intersection[axis] = limit;
      clipped.push(intersection);
    }
    if (after >= 0) clipped.push(point);
    previous = point;
  }
  return clipped;
}

const vertexKey = (p: Vector2): string => `${Math.round(p.x * 1e9)},${Math.round(p.y * 1e9)}`;

/** Clip the backend's XY sector, then extrude it through the TCP box height. */
export function buildArSweepVolume(bounds: SweepBounds): BufferGeometry | null {
  const {min_m: min, max_m: max, sweep_xy_m: xy} = bounds;
  if (min.length !== 3 || max.length !== 3
      || !min.every((lo, i) => Number.isFinite(lo) && Number.isFinite(max[i]) && lo < max[i])
      || !xy || xy.length < 3 || xy.length > 130
      || !xy.every(p => p.length === 2 && p.every(Number.isFinite))) return null;

  const contour = xy.map(([x,y]) => new Vector2(x,y));
  const triangles = ShapeUtils.triangulateShape(contour, []);
  const vertices: number[] = [];
  const outline = new Map<string, readonly [Vector2,Vector2]>();
  const emit = (p:Vector2, z:number) => vertices.push(p.x,z,-p.y);

  for (const triangle of triangles) {
    let face = triangle.map(index => contour[index]);
    face = clipFace(face,'x',min[0],1);
    face = clipFace(face,'x',max[0],-1);
    face = clipFace(face,'y',min[1],1);
    face = clipFace(face,'y',max[1],-1);
    face = face.filter((point,index) => vertexKey(point) !== vertexKey(face[(index+face.length-1)%face.length]));
    const area = ShapeUtils.area(face);
    if (Math.abs(area) < 1e-12) continue;
    if (area < 0) face.reverse();

    for (let i=1; i+1<face.length; i++) {
      const a=face[0], b=face[i], c=face[i+1];
      if (Math.abs(ShapeUtils.area([a,b,c])) < 1e-12) continue;
      emit(a,max[2]); emit(b,max[2]); emit(c,max[2]);
      emit(c,min[2]); emit(b,min[2]); emit(a,min[2]);
    }
    // Neighboring clipped triangles share an edge. Extrude only what remains
    // on the outside, including the vertical faces created by box clipping.
    for (let i=0; i<face.length; i++) {
      const a=face[i], b=face[(i+1)%face.length];
      const edge=[vertexKey(a),vertexKey(b)].sort().join(';');
      if (!outline.delete(edge)) outline.set(edge,[a,b]);
    }
  }

  for (const [a,b] of outline.values()) {
    emit(a,min[2]); emit(b,min[2]); emit(b,max[2]);
    emit(a,min[2]); emit(b,max[2]); emit(a,max[2]);
  }
  if (!vertices.length) return null;
  return new BufferGeometry().setAttribute('position',new Float32BufferAttribute(vertices,3));
}
