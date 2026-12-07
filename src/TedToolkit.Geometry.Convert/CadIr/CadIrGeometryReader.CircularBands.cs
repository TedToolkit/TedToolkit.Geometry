// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the meridian seam construction in SolidCore's STEP assembly.

using System.Text.Json;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private sealed partial class RegionAssembly
    {
        private bool TryReadCircularBand(string id, ISurface3d surface, ParameterLoopUse first, ParameterLoopUse second,
            bool reversed, double faceTolerance, double tolerance)
        {
            var axial = surface switch
            {
                CylinderSurface3d cylinder => cylinder.Frame,
                ConeSurface3d cone => cone.Frame,
                _ => (Frame3d?)null,
            };
            if (axial is not { } frame || ReadFullRim(first, frame) is not { } a || ReadFullRim(second, frame) is not { } b)
                return false;
            var (lower, upper) = a.Local.Z < b.Local.Z ? (a, b) : (b, a);
            if (!(lower.Local.Z < upper.Local.Z))
                return false;

            var lowerDirection = new Vector2d(lower.Local.X, lower.Local.Y);
            var upperDirection = new Vector2d(upper.Local.X, upper.Local.Y);
            var reach = Math.Max(tolerance, Math.Max(_vertices[lower.Vertex].Tolerance, _vertices[upper.Vertex].Tolerance));
            var radial = frame.XAxis.Scale(lower.Local.X).Add(frame.YAxis.Scale(lower.Local.Y));
            if (!(lowerDirection.Length > reach && upperDirection.Length > reach && lowerDirection.Dot(upperDirection) > 0) ||
                Math.Abs(lowerDirection.Cross(upperDirection)) > reach * Math.Min(lowerDirection.Length, upperDirection.Length) ||
                !radial.TryNormalizeDirection(out var x) || !Frame3d.TryCreate(frame.Origin, x, frame.ZAxis.Cross(x), out var chart))
                return false;

            IBrepFaceLabel label = surface is ConeSurface3d conical
                ? new ConeFaceLabel(chart, conical.RadiusAtOrigin, conical.HalfAngleRadians)
                : new CylinderFaceLabel(chart, ((CylinderSurface3d)surface).Radius);
            var form = SurfaceSplineForm.Create(label, new(0, lower.Local.Z, Math.Tau, upper.Local.Z), tolerance);
            var domain = form.ModeledDomain;
            var low = ReadRimLoop(lower.Use, domain.Min.X, domain.Max.X, domain.Min.Y);
            var high = ReadRimLoop(upper.Use, domain.Max.X, domain.Min.X, domain.Max.Y);
            var (meridian, lowU) = form.CreateIsoTrimAtU(domain.Min.X);
            var (_, highU) = form.CreateIsoTrimAtU(domain.Max.X);
            var range = new ParameterInterval(meridian.DomainStart, meridian.DomainEnd);
            var seam = _edges.Count;
            _edges.Add(new(BrepConverter.WriteCurve(meridian), range.Min, range.Max, lower.Vertex, upper.Vertex, false, null));
            _spatial.Add(new(meridian, range));
            var loop = _loops.Count;
            _loops.Add(new([
                .. low.Trims, new(seam, null, false, UvCurveConverter.ToRecord(highU)),
                .. high.Trims, new(seam, null, true, UvCurveConverter.ToRecord(lowU)),
            ]));
            _faces.Add(BrepConverter.CreateAnalyticFace(form, [loop], reversed) with { Tolerance = faceTolerance });
            _faceOrigins.Add(id);
            return true;

            LoopRecord ReadRimLoop(ParameterLoopUse use, double from, double to, double across)
            {
                var natural = use with { IsReversed = use.IsReversed ^ reversed };
                if (!BrepConverter.TryRecoverFittedParameterLoop(form.Spline, _edges, [natural], out var record, tolerance, domain) ||
                    !StepGeometryReader.MatchesBandEnds(record, from, to, across, SurfaceParameterAxis.U))
                    throw new JsonException($"A CADIR rim of face '{id}' does not traverse both sides of its meridian.");
                return record;
            }
        }

        private (ParameterLoopUse Use, int Vertex, Point3d Local)? ReadFullRim(ParameterLoopUse use, Frame3d frame)
        {
            var edge = _edges[use.Edge];
            if (_spatial[use.Edge] is not { Curve: Circle3d, Interval.Length: >= SurfaceSplineForm.WholeTurn } ||
                edge.StartVertex is not int vertex || edge.EndVertex != vertex)
                return null;
            return (use, vertex, frame.ToLocal(Read(_vertices[vertex].Point)));
        }
    }
}
