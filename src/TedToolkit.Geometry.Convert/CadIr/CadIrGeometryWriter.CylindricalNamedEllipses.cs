// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the independent carrier and pcurve stations in solidcore-cadir/src/write.rs::{edge, carried, named_interval}.

using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryWriter
{
    private sealed partial class DocumentWriter
    {
        internal int[] CaptureTableCounts() => [.. Tables().Select(table => table.Count)];

        internal DocumentWriter CopyAppendedBody(int[] firstRows)
        {
            var result = new DocumentWriter(linearTolerance);
            var sources = Tables();
            var destinations = result.Tables();
            for (var i = 0; i < sources.Length; i++)
                for (var row = firstRows[i]; row < sources[i].Count; row++)
                    destinations[i].Add(sources[i][row]!.DeepClone());
            return result;
        }

        private JsonArray[] Tables() => [Bodies, Regions, Shells, Faces, Loops, Coedges, Edges, Vertices, Points, Surfaces, Curves, Pcurves];
    }

    private sealed partial class BodyWriter
    {
        private BSplineSurface? _openCylinderChart;
        private int? _cylindricalFace;
        private int? _sharedCylindricalEllipseEdge;
        private int _sharedPlaneUseCount;

        private int[]? PrepareCylindricalEllipse(string kind, ImmutableArray<ImmutableArray<int>> regions)
        {
            // These bounded sheets admit a complete replay of the reader with their actual
            // tolerances, owners and radial cycles, including both charts of a shared edge.
            if (kind != "sheet" || regions is not [[var shell]])
                return null;
            var uses = record.Shells[shell].Faces;
            if (uses is [var use])
                return PrepareOpenCylinder(use);

            // Open sheets can store two sides of each face. WriteShell uses the first side.
            if (uses.DistinctBy(side => side.Face).Take(3).ToArray() is not [var first, var second])
                return null;
            var (plane, cylinder) = record.Faces[first.Face].Plane is not null ? (first, second) : (second, first);
            return TryReadSharedEllipse(plane, cylinder, out var shared, out var planeUseCount)
                ? PrepareOpenCylinder(cylinder, shared, planeUseCount) : null;
        }

        private bool TryReadSharedEllipse(FaceUseRecord planeUse, FaceUseRecord cylinderUse, out int edge, out int planeUseCount)
        {
            edge = default;
            planeUseCount = default;
            var plane = record.Faces[planeUse.Face];
            var cylinder = record.Faces[cylinderUse.Face];
            if (plane is not { Plane: PlaneSurfaceRecord, Loops: [var planarLoop], ProceduralBlend: null, ScrewSweep: null } ||
                cylinder.Loops is not [var curvedLoop])
                return false;
            var planar = record.Loops[planarLoop].Trims;
            var curved = record.Loops[curvedLoop].Trims;
            if (planar.Length is < 3 or > SurfaceParameterCurves.MaximumBoundaryUses || planar.Any(trim => trim.Edge is null) ||
                planar.Select(trim => trim.Edge).Distinct().Count() != planar.Length || curved.Length != 4)
                return false;
            var common = planar.Where(trim => curved.Any(other => other.Edge == trim.Edge)).ToArray();
            if (common is not [var occurrence] || occurrence.Edge is not int target ||
                record.Edges[target].CurveLabel is not EllipseRecord)
                return false;
            var neighbor = curved.First(trim => trim.Edge == target);
            if ((occurrence.IsReversed ^ planeUse.IsReversed) == (neighbor.IsReversed ^ cylinderUse.IsReversed))
                return false;

            edge = target;
            planeUseCount = planar.Length;
            return true;
        }

        private int[]? PrepareOpenCylinder(FaceUseRecord use, int? shared = null, int planeUseCount = 0)
        {
            var face = record.Faces[use.Face];
            if (face is not
                {
                    SurfaceLabel: CylinderSurfaceRecord support, Plane: null, ProceduralBlend: null, ScrewSweep: null,
                    Surface: { DegreeU: 2, DegreeV: 1, Controls.Length: 6 } form, Loops: [var loop],
                } || form.Weights.IsDefaultOrEmpty)
                return null;

            var trims = record.Loops[loop].Trims;
            if (trims.Length != 4 || trims.Any(trim => trim.Edge is null) ||
                trims.Select(trim => trim.Edge).Distinct().Count() != 4 ||
                shared is null && trims.Count(trim => record.Edges[trim.Edge!.Value].CurveLabel is EllipseRecord) != 1)
                return null;

            try
            {
                var surface = SurfaceConverter.ReadSpline(form);
                var bounds = surface.ActiveSurfaceBounds;
                var natural = new FaceDomainRecord(bounds.U.Min, bounds.V.Min, bounds.U.Max, bounds.V.Max);
                var allowance = Math.Clamp(_tolerance, 1e-7, 1) / 8;
                if ((face.ModeledDomain is { } domain && domain != natural) ||
                    !ReferenceEquals(surface, surface.Extract(bounds)) ||
                    SplineClosure.GetClosedAxes(surface) != (false, false) ||
                    !surface.IsWithinStripSupport(bounds, SurfaceConverter.ToKernel(support), 0, allowance, default))
                    return null;

                // WriteSurface emits this same clamped net with an identity UV chart. An open net
                // does not trigger the reader's periodic realignment.
                _openCylinderChart = surface;
                _cylindricalFace = use.Face;
                _sharedCylindricalEllipseEdge = shared;
                _sharedPlaneUseCount = planeUseCount;
                return document.CaptureTableCounts();
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return null;
            }
        }

        private void CheckCylindricalEllipse(int[] firstRows)
        {
            if (_namedConics.Count == 0)
                return;
            if (_namedConics.Count != 1 || _namedLines.Count != 0 ||
                !_namedConics.Values.Single().CanReadCylindricalSheet(document.CopyAppendedBody(firstRows)))
                _namedConics.Clear();
        }
    }

    private sealed partial class NamedConicCandidate
    {
        internal bool AcceptsCylindricalCoedge(BSplineSurface surface, TrimRecord? trim, JsonObject? pcurve, WrittenEdge carrier)
        {
            if (conic is not Ellipse3d || trim?.ParameterCurve is not HomogeneousSplineCurve2dRecord
                { Degree: 4, Controls.Length: 5 } raw || pcurve is null ||
                pcurve["degree"]!.GetValue<int>() != raw.Degree || pcurve["poles"]!["form"]!.GetValue<string>() != "rational")
                return false;

            var active = trim.ParameterInterval ?? new(raw.Knots[raw.Degree], raw.Knots[raw.Controls.Length]);
            var knots = pcurve["knots"]!.AsArray();
            var poles = pcurve["poles"]!["points"]!.AsArray();
            if (active.Start != carrier.First || active.End != carrier.Last ||
                knots.Count != raw.Knots.Length || poles.Count != raw.Controls.Length)
                return false;
            for (var i = 0; i < knots.Count; i++)
                if (knots[i]!.GetValue<double>() != raw.Knots[i])
                    return false;

            var points = new Point3d[poles.Count];
            var weights = new double[poles.Count];
            for (var i = 0; i < poles.Count; i++)
            {
                var pole = poles[i]!;
                var point = pole["point"]!;
                var u = point["u"]!.GetValue<double>();
                var v = point["v"]!.GetValue<double>();
                var weight = pole["weight"]!.GetValue<double>();
                var original = raw.Controls[i];
                if (!(weight > 0 && weight == original.Weight &&
                      u == original.Numerator.X / weight && v == original.Numerator.Y / weight))
                    return false;
                points[i] = new(u, v, 0);
                weights[i] = weight;
            }

            try
            {
                // This is the serialized UV spline in the retained tensor-product chart. Its own
                // quartic basis provides the spatial lift in the original edge's parameters.
                var parameters = new BSplineCurve(raw.Degree, points, raw.Knots.AsSpan(), weights);
                return form.TryBoundLiftGap(parameters, surface, out var lift, new(active.Start, active.End), fit / 8, fit) && lift <= fit;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }

        internal bool CanReadCylindricalSheet(DocumentWriter copy, int planeUseCount = 0)
        {
            var edge = copy.Edges.OfType<JsonObject>().FirstOrDefault(row => row["id"]!.GetValue<string>() == range.Id);
            if (edge?["carrier"] is not JsonObject carrier)
                return false;
            var curveId = carrier["curve"]!.GetValue<string>();
            var curve = copy.Curves.OfType<JsonObject>().FirstOrDefault(row => row["id"]!.GetValue<string>() == curveId);
            if (curve is null)
                return false;

            // ReadFace rebuilds every UV trim. Test the real typed carrier and its complete
            // emitted rings before replacing the spline in the output document.
            try
            {
                SetCarrier(carrier, curve, geometry.DeepClone());
                var result = CadIrGeometryReader.ReadBodies(copy.Serialize());
                if (!result.Failures.IsEmpty || result.Regions is not [{ Record: var read }] ||
                    !(planeUseCount == 0 ? read.Faces.Length == 1 && read.Edges.Length == 4 && read.Loops is [{ Trims.Length: 4 }]
                        : HasSharedEllipse(read, planeUseCount)))
                    return false;
                read.ValidateTopology(requireMatchingTrimParameters: true);
                return true;
            }
            catch (Exception error) when (error is JsonException or ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }

        private static bool HasSharedEllipse(BrepRecord read, int planeUseCount)
        {
            if (read.Faces.Length != 2 || read.Edges.Length != planeUseCount + 3 || read.Loops.Length != 2)
                return false;
            var plane = read.Faces.FirstOrDefault(face => face.Plane is not null);
            var cylinder = read.Faces.FirstOrDefault(face => face.Surface is not null);
            if (plane is not { Loops: [var planarLoop] } || cylinder is not { Loops: [var curvedLoop] } ||
                read.Loops[planarLoop].Trims.Length != planeUseCount || read.Loops[curvedLoop].Trims.Length != 4)
                return false;
            var curved = read.Loops[curvedLoop].Trims;
            var common = read.Loops[planarLoop].Trims.Where(trim => curved.Any(other => other.Edge == trim.Edge)).ToArray();
            return common is [var first] && first.Edge is int shared && read.Edges[shared].Curve is EllipseRecord;
        }
    }
}
