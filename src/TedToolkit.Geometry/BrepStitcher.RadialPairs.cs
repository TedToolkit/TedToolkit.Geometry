// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts RadialGlue in solidcore/src/heal/stitch/p2.rs.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    private sealed partial class StitchState
    {
        private double EdgePairTolerance(BrepEdgeId first, BrepEdgeId second, double passTolerance, bool useLocalZones) =>
            !_strictTolerance && (useLocalZones || _vertexTolerances is not null)
                ? Math.Max(passTolerance, _edges[first.Index].Tolerance + _edges[second.Index].Tolerance)
                : passTolerance;

        private bool WouldCrossLaminaPairs(BrepEdgeId first, BrepEdgeId second, List<BrepEdgeId> group,
            double passTolerance, bool useLocalZones)
        {
            if (group.Count < 4 || _edgeFaces[first.Index].Count != 1 || _edgeFaces[second.Index].Count != 1)
                return false;

            var edge = _edges[first.Index];
            var midpoint = edge.Interval.Midpoint;
            var jet = edge.Curve.EvaluateJet(midpoint, SplineKnotSide.Right);
            if (!jet.FirstDerivative.TryNormalizeDirection(out var axis) ||
                Drop(_edges[second.Index], jet.Position, .5) is not { } mate ||
                !TryReadStitchBinormal(first, midpoint, out var start) ||
                !TryReadStitchBinormal(second, mate.Parameters.Min, out var end))
                return false;

            start = ProjectToRadialPlane(start);
            var side = axis.Cross(start);
            var finishAngle = Angle(end);
            var between = false;
            var outside = false;
            var faces = new HashSet<int> { _edgeFaces[first.Index][0], _edgeFaces[second.Index][0] };
            foreach (var other in group)
            {
                if (other == first || other == second || _edgeFaces[other.Index].Count != 1)
                    continue;
                var zone = EdgePairTolerance(first, other, passTolerance, useLocalZones);
                if (Drop(_edges[other.Index], jet.Position, .5) is not { } drop || drop.Distance > zone ||
                    !TryCompareEdges(first, other, zone, out _))
                    continue;

                // A face meeting the curve twice can sew its own seam or collapse as a sliver.
                if (!faces.Add(_edgeFaces[other.Index][0]) || !TryReadStitchBinormal(other, drop.Parameters.Min, out var binormal))
                    return false;
                var angle = Angle(binormal);
                between |= angle > 0 && angle < finishAngle;
                outside |= angle > finishAngle;
            }
            return between && outside;

            Vector3d ProjectToRadialPlane(Vector3d direction) => direction.Subtract(axis.Scale(direction.Dot(axis)));

            double Angle(Vector3d direction)
            {
                var projected = ProjectToRadialPlane(direction);
                var angle = Math.Atan2(projected.Dot(side), projected.Dot(start));
                return angle < 0 ? angle + Math.Tau : angle;
            }
        }

        private bool TryReadStitchBinormal(BrepEdgeId id, double parameter, out Vector3d direction)
        {
            var face = _source.Faces[_edgeFaces[id.Index][0]];
            foreach (var loop in face.Loops)
            {
                var boundary = _loops[loop.Index];
                for (var i = 0; i < boundary.TrimCount; i++)
                {
                    var trim = boundary.GetTrim(i);
                    if (trim.Edge == id && _source.TryGetEdgeUseBinormal(face, trim, _edges[id.Index], parameter,
                            reverseFace: false, out var frame, projectWhenTrimMissing: true))
                    {
                        direction = frame.Binormal;
                        return true;
                    }
                }
            }
            direction = default;
            return false;
        }
    }
}
