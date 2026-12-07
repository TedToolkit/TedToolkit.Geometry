// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts projected unsupported-face bounds and shadow cuts in solidcore/src/hlr.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

internal sealed class OrthographicShadowIndex
{
    private readonly Shadow[] _boxes;

    internal OrthographicShadowIndex(List<OcclusionFace> faces, Frame3d frame,
        HashSet<OrthographicUnsupportedFace> unsupported, CancellationToken cancellationToken)
    {
        var boxes = new List<Shadow>();
        foreach (var face in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (face.Region is not null && !unsupported.Contains(new(face.Body, face.Id)))
                continue;
            var bounds = face.Bounds;
            var screen = Bounds2d.Empty;
            var nearest = double.NegativeInfinity;
            for (var corner = 0; corner < 8; corner++)
            {
                var local = frame.ToLocal(new Point3d((corner & 1) == 0 ? bounds.Min.X : bounds.Max.X,
                    (corner & 2) == 0 ? bounds.Min.Y : bounds.Max.Y, (corner & 4) == 0 ? bounds.Min.Z : bounds.Max.Z));
                if (!local.IsFinite)
                    throw new ArithmeticException("An excluded face's projected bounds exceed available precision.");
                screen = screen.Include(new(local.X, local.Y));
                nearest = Math.Max(nearest, local.Z);
            }
            boxes.Add(new(screen, nearest));
        }
        _boxes = boxes.OrderBy(box => box.Screen.Min.X).ToArray();
    }

    internal ImmutableArray<ParameterInterval> Intervals(ProjectedCurveTrack track, Frame3d frame, CancellationToken cancellationToken)
    {
        if (_boxes.Length == 0)
            return [];
        cancellationToken.ThrowIfCancellationRequested();
        var prepared = new ProjectedCurveTracks.PreparedTrack(track, frame, requested: false);
        var screen = prepared.Bounds;
        var intervals = new List<ParameterInterval>();
        var world = prepared.Spline;
        var controls = new Point3d[world.ControlPoints.Length];
        var far = double.PositiveInfinity;
        var near = double.NegativeInfinity;
        for (var i = 0; i < controls.Length; i++)
        {
            controls[i] = frame.ToLocal(world.ControlPoints[i]);
            if (!controls[i].IsFinite)
                throw new ArithmeticException("A projected shadow track exceeds available precision.");
            far = Math.Min(far, controls[i].Z);
            near = Math.Max(near, controls[i].Z);
        }

        BSplineCurve? local = null;
        foreach (var box in _boxes)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (box.Screen.Min.X > screen.Max.X)
                break;
            if (far >= box.NearestDepth || !screen.TryIntersect(box.Screen, out _))
                continue;
            var inside = new List<ParameterInterval> { new(world.DomainStart, world.DomainEnd) };
            if (screen.Min.X < box.Screen.Min.X)
                inside = Clip(inside, new(new(box.Screen.Min.X, 0, 0), new(1, 0, 0)), includeCoplanar: true);
            if (screen.Max.X > box.Screen.Max.X)
                inside = Clip(inside, new(new(box.Screen.Max.X, 0, 0), new(-1, 0, 0)), includeCoplanar: true);
            if (screen.Min.Y < box.Screen.Min.Y)
                inside = Clip(inside, new(new(0, box.Screen.Min.Y, 0), new(0, 1, 0)), includeCoplanar: true);
            if (screen.Max.Y > box.Screen.Max.Y)
                inside = Clip(inside, new(new(0, box.Screen.Max.Y, 0), new(0, -1, 0)), includeCoplanar: true);
            if (near >= box.NearestDepth)
                inside = Clip(inside, new(new(0, 0, box.NearestDepth), new(0, 0, -1)), includeCoplanar: false);

            foreach (var range in inside)
            {
                var low = prepared.SourceParameter(range.Min, world.Evaluate(range.Min, SplineKnotSide.Right));
                var high = prepared.SourceParameter(range.Max, world.Evaluate(range.Max, SplineKnotSide.Left));
                if (high > low)
                    intervals.Add(new(low, high));
            }
        }
        intervals.Sort(static (a, b) => a.Min.CompareTo(b.Min));
        var united = ImmutableArray.CreateBuilder<ParameterInterval>();
        foreach (var interval in intervals)
        {
            if (united.Count > 0 && interval.Min <= united[^1].Max)
                united[^1] = new(united[^1].Min, Math.Max(united[^1].Max, interval.Max));
            else
                united.Add(interval);
        }
        return united.ToImmutable();

        List<ParameterInterval> Clip(List<ParameterInterval> source, Plane3d plane, bool includeCoplanar)
        {
            if (source.Count == 0)
                return source;
            local ??= BSplineCurve.FromControlNet(world.Degree, controls, world.Knots, world.Weights);
            var retained = new List<ParameterInterval>();
            foreach (var interval in source)
            {
                cancellationToken.ThrowIfCancellationRequested();
                foreach (var region in local.ClassifyAgainstPlane(plane, interval))
                    if (region.Parameters.Length > 0 && (region.Side == CurvePlaneSide.Positive ||
                        includeCoplanar && region.Side == CurvePlaneSide.Coplanar))
                        retained.Add(region.Parameters);
            }
            return retained;
        }
    }

    private readonly record struct Shadow(Bounds2d Screen, double NearestDepth);
}
