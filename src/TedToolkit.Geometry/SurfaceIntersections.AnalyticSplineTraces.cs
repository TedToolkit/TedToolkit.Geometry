// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic and algebraic pair roles and arc emission in ssi/src/trace2d.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private static bool TryTraceImplicitPair(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        SplineIntersectionEquation firstEquation, SplineIntersectionEquation secondEquation,
        double tolerance, SplinePatchSearchState? state, CancellationToken cancellationToken,
        [NotNullWhen(true)] out SplineTraceIntersection? intersection, bool allowCoincidence)
    {
        intersection = null;
        if (firstEquation.Degree == 0 && secondEquation.Degree == 0)
            return false;
        var parametricIsFirst = firstEquation.Degree == 0 || secondEquation.Degree > 0 &&
            Rank(first, firstEquation).CompareTo(Rank(second, secondEquation)) >= 0;
        try
        {
            return allowCoincidence && TryTraceCoincidentPair(first, second, firstEquation, secondEquation, tolerance, state, cancellationToken, out intersection) ||
                new ImplicitPairTracer(first, second, parametricIsFirst, parametricIsFirst ? secondEquation : firstEquation,
                    tolerance, cancellationToken).Run(state, out intersection);
        }
        catch (ArithmeticException)
        {
            return false;
        }

        static (bool NoPole, int Degree) Rank(PreparedSplineIntersectionPatch patch, SplineIntersectionEquation equation) =>
            (patch.CollapsedSides == SurfaceBoundarySides.None, equation.Degree);
    }

    private sealed partial class ImplicitPairTracer(PreparedSplineIntersectionPatch first, PreparedSplineIntersectionPatch second,
        bool parametricIsFirst, SplineIntersectionEquation equation, double tolerance, CancellationToken cancellationToken)
    {
        private const double DomainSlack = 1e-12;
        private readonly PreparedSplineIntersectionPatch _parametric = parametricIsFirst ? first : second;
        private readonly PreparedSplineIntersectionPatch _implicit = parametricIsFirst ? second : first;
        private readonly List<ReadOnlyMemory<SurfaceIntersectionTracePoint>> _arcs = [];
        private readonly List<SurfaceIntersectionSample> _contacts = [];
        private readonly List<SurfaceIntersectionSample> _junctions = [];
        private Point2d[] _clipSites = [];
        private SplineTraceSettings _settings;
        private Bounds3d _implicitBounds;

        internal bool Run(SplinePatchSearchState? state, [NotNullWhen(true)] out SplineTraceIntersection? intersection)
        {
            intersection = null;
            var boundsA = _parametric.IntersectionHull;
            var boundsB = _implicit.IntersectionHull;
            _implicitBounds = boundsB;
            _settings = ReadSplineTraceSettings(boundsA, boundsB, tolerance);
            if (!_settings.IsValid)
                return false;
            if (!boundsA.Expand(_settings.Padding).TryIntersect(boundsB, out _))
            {
                intersection = new([], [], []);
                return true;
            }
            foreach (var cell in _parametric.Pieces.Span)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!cell.ReadIntersectionHull().Expand(_settings.Padding).TryIntersect(boundsB, out _))
                    continue;
                if (!cell.TryTraceImplicitCell(equation, tolerance, out var trace, cancellationToken))
                    return false;
                if (trace.Sections.Length > 0)
                    _clipSites = ReadClipSites(cell);
                foreach (var section in trace.Sections.Span)
                    if (!ClipSection(cell.Surface, section))
                        return false;

                foreach (var parameters in trace.IsolatedContacts.Span)
                {
                    if (!TryContact(cell.Surface, parameters, out var contact))
                        return false;
                    if (contact is { } accepted)
                        AddDistinct(_contacts, accepted);
                }
                foreach (var junction in trace.Junctions.Span)
                {
                    if (!TryContact(cell.Surface, junction.Parameters, out var contact))
                        return false;
                    foreach (var exit in junction.BranchExits.Span)
                    {
                        if (!TryPlace(ReadPoint(cell.Surface, exit), null, out var located, out _))
                            return false;
                        if (located is not { } end)
                            continue;
                        if (contact is not { } center)
                        {
                            // Clip the small saddle connector with the same signed chart margin as the sweeps.
                            if (!ClipConnector(cell.Surface, junction.Parameters, exit, end))
                                return false;
                            continue;
                        }
                        var arc = new SurfaceIntersectionTracePoint[] { new(end, 0, 0), new(center, 0, 0) };
                        Orient(arc, end);
                        _arcs.Add(arc);
                    }
                    if (contact is { } accepted)
                        AddDistinct(_junctions, accepted);
                }
            }

            var junctionPoints = _junctions.ConvertAll(static q => q.Point).ToArray();
            if (state is not null)
                state.ArcsBeforeAssembly += _arcs.Count;
            var joined = JoinSplineIntersectionArcs(_arcs, junctionPoints, _settings.Link, _settings.Resolution, cancellationToken);
            if (!TryFitJoinedSplineTraces(first, second, joined, tolerance, cancellationToken, out var fits))
            {
                state?.Fail(SplinePatchSearchFailureKind.FitFailed, joined[0].Points.Span[0].Sample.Point);
                return false;
            }
            intersection = new(fits, _contacts.ToArray(), _junctions.ToArray());
            return true;
        }

        private bool TryContact(BSplineSurface cell, Point2d uv, out SurfaceIntersectionSample? result)
        {
            var sample = ReadPoint(cell, uv);
            var point = sample.Point;
            if (equation.TryProject(point, out var foot) &&
                point.OffsetFrom(foot).Length <= tolerance)
                sample = sample with { Point = foot };
            if (!TryPlace(sample, null, out result, out _))
                return false;
            if (result is { } paired)
            {
                var other = _implicit.Surface.Evaluate(
                    parametricIsFirst ? paired.SecondParameters.X : paired.FirstParameters.X,
                    parametricIsFirst ? paired.SecondParameters.Y : paired.FirstParameters.Y);
                if (point.OffsetFrom(other).Length > tolerance)
                    return false;
                result = paired with { Point = point.Along(other.OffsetFrom(point), .5) };
            }
            return true;
        }

        private void AddDistinct(List<SurfaceIntersectionSample> sites, SurfaceIntersectionSample sample)
        {
            if (!sites.Any(old => old.Point.OffsetFrom(sample.Point).Length <= _settings.Link))
                sites.Add(sample);
        }

        private void Orient(SurfaceIntersectionTracePoint[] arc, SurfaceIntersectionSample at)
        {
            var mid = arc.Length / 2;
            var from = arc[Math.Max(0, mid - 1)].Sample.Point;
            var to = arc[Math.Min(arc.Length - 1, mid + 1)].Sample.Point;
            if (TryReadTraceJet(first.Surface, at.FirstParameters, allowContinuation: false, out var a) &&
                TryReadTraceJet(second.Surface, at.SecondParameters, allowContinuation: false, out var b) &&
                a.Normal.Cross(b.Normal).Dot(to.OffsetFrom(from)) < 0)
                Array.Reverse(arc);
        }

        private static FieldPoint ReadPoint(BSplineSurface cell, Point2d uv) =>
            new(cell.Evaluate(uv.X, uv.Y), uv);
    }
}
