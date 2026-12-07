// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic pole cap used by SolidCore's CADIR and STEP assemblies.

using System.Text.Json;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private sealed partial class RegionAssembly
    {
        private bool TryReadCirclePoleCap(string id, ISurface3d surface, ParameterLoopUse[] rim, int poleVertex,
            bool reversed, double faceTolerance, double tolerance)
        {
            if (rim is not [var ring] || _spatial[ring.Edge] is not { Curve: Circle3d, Interval.Length: >= SurfaceSplineForm.WholeTurn })
                return false;
            var edge = _edges[ring.Edge];
            if (edge.StartVertex is not int rimVertex || edge.EndVertex != rimVertex)
                return false;
            var frame = surface switch
            {
                ConeSurface3d cone => cone.Frame,
                SphereSurface3d sphere => sphere.Frame,
                _ => (Frame3d?)null,
            };
            if (frame is not { } original)
                return false;
            var point = Read(_vertices[rimVertex].Point);
            var local = original.ToLocal(point);
            var radial = original.XAxis.Scale(local.X).Add(original.YAxis.Scale(local.Y));
            if (!radial.TryNormalizeDirection(out var x) ||
                !Frame3d.TryCreate(original.Origin, x, original.ZAxis.Cross(x), out var chart))
                throw new JsonException($"The CADIR cap '{id}' starts at an indeterminate meridian.");

            var pole = Read(_vertices[poleVertex].Point);
            var poleLocation = original.ToLocal(pole).Z;
            IBrepFaceLabel label;
            double poleV, rimV, exactPoleLocation;
            if (surface is ConeSurface3d conical)
            {
                label = new ConeFaceLabel(chart, conical.RadiusAtOrigin, conical.HalfAngleRadians);
                poleV = exactPoleLocation = -conical.RadiusAtOrigin / conical.Slope;
                rimV = local.Z;
            }
            else
            {
                var spherical = (SphereSurface3d)surface;
                label = new SphereFaceLabel(chart, spherical.Radius);
                exactPoleLocation = Math.CopySign(spherical.Radius, poleLocation);
                poleV = Math.CopySign(Math.PI / 2, poleLocation);
                rimV = Math.Atan2(local.Z, double.Hypot(local.X, local.Y));
            }
            var expected = original.Origin.Along(original.ZAxis, exactPoleLocation);
            if (!expected.IsFinite || pole.OffsetFrom(expected).Length > Math.Max(tolerance, _vertices[poleVertex].Tolerance) ||
                rimV == poleV)
                throw new JsonException($"The CADIR cap '{id}' has a vertex away from its pole.");

            var towardMinimum = poleV < rimV;
            var (lower, upper) = towardMinimum ? (poleV, rimV) : (rimV, poleV);
            var form = SurfaceSplineForm.Create(label, new(0, lower, Math.Tau, upper), tolerance);
            var domain = form.ModeledDomain;
            var natural = ring with { IsReversed = ring.IsReversed ^ reversed };
            if (!BrepConverter.TryRecoverFittedParameterLoop(form.Spline, _edges, [natural], out var boundary, tolerance, domain))
                throw new JsonException($"The CADIR cap '{id}' does not lift its rim.");

            var alongStart = towardMinimum ? domain.Max.X : domain.Min.X;
            var alongEnd = towardMinimum ? domain.Min.X : domain.Max.X;
            var rimAcross = towardMinimum ? domain.Max.Y : domain.Min.Y;
            var poleAcross = towardMinimum ? domain.Min.Y : domain.Max.Y;
            if (!StepGeometryReader.MatchesBandEnds(boundary, alongStart, alongEnd, rimAcross, SurfaceParameterAxis.U))
                throw new JsonException($"The CADIR cap '{id}' does not traverse both sides of its meridian.");
            var (meridianCurve, startTrim) = form.CreateIsoTrimAtU(alongStart);
            var (_, endTrim) = form.CreateIsoTrimAtU(alongEnd);
            var range = new ParameterInterval(meridianCurve.DomainStart, meridianCurve.DomainEnd);
            var seam = _edges.Count;
            _edges.Add(new(BrepConverter.WriteCurve(meridianCurve), range.Min, range.Max, towardMinimum ? poleVertex : rimVertex,
                towardMinimum ? rimVertex : poleVertex, false, null));
            _spatial.Add(new(meridianCurve, range));
            var loop = _loops.Count;
            _loops.Add(new([
                .. boundary.Trims,
                new(seam, null, towardMinimum, UvCurveConverter.ToRecord(endTrim)),
                new(null, poleVertex, false, new SplineCurve2dRecord(1, [new(alongEnd, poleAcross), new(alongStart, poleAcross)], [0, 0, 1, 1])),
                new(seam, null, !towardMinimum, UvCurveConverter.ToRecord(startTrim)),
            ]));
            _faces.Add(BrepConverter.CreateAnalyticFace(form, [loop], reversed) with { Tolerance = faceTolerance });
            _faceOrigins.Add(id);
            return true;
        }
    }
}
