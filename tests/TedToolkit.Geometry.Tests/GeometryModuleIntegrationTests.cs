// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class GeometryModuleIntegrationTests
{
    [Test]
    public async Task Should_register_round_faces_and_measure_the_missing_station()
    {
        var (raw, round) = await SolidCoreReference.ReadRecord("round_face_datums",
            "TEDTOOLKIT_ROUND_FACE_DATUMS_REFERENCE", "exact");
        var scan = (await SolidCoreReference.ReadObservations("scan_datums", "TEDTOOLKIT_SCAN_DATUMS_REFERENCE"))["measured"];
        var spacing = await SolidCoreReference.ReadObservations("extended_levels_and_spacing",
            "TEDTOOLKIT_EXTENDED_LEVELS_AND_SPACING_REFERENCE");
        var record = BrepConverter.FromSolidCoreRecord(raw);
        var face = new BrepFaceId((int)round["exact-index"].Single());
        var center = DatumOperations.GetFaceCenter(record, face);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var sensor = new Transform3d(new(scan[0], scan[1], scan[2]), new(scan[4], scan[5], scan[6]),
            new(scan[7], scan[8], scan[9]), new Vector3d(scan[10], scan[11], scan[12]));
        var primary = new Plane3d(new(1, 2, 3), new(0, 3, 4));
        await Assert.That(ScanDatum3d.TryUsePlane(primary, out var fit)).IsTrue();
        await Assert.That(ScanAlignmentOperations.TryAlign(fit, primary.Origin, new(4, 4, 4), new(4, -5, 7),
            Frame3d.Identity, out var alignment)).IsTrue();
        List<RoundItem> items = [];
        foreach (var x in new[] { 0d, 88.75, 266.25, 355 })
        {
            var station = new Point3d(x, 0, 0);
            var scannedBody = body.Translate(station.OffsetFrom(center)).Transform(sensor);
            var registered = scannedBody.Transform(alignment.Alignment.Transform);
            var written = BrepConverter.ToRecord(registered);
            // A rigid registration retains every authored circle carrier and the selected exact-round definition.
            await Assert.That(written.Edges.Count(edge => edge.CurveLabel is CircleRecord))
                .IsEqualTo(record.Edges.Count(edge => edge.CurveLabel is CircleRecord));
            var roundFace = written.Faces[face.Index];
            await Assert.That(roundFace.SurfaceLabel is ExactRoundSurfaceRecord).IsTrue();
            if (x == 266.25)
            {
                var exact = (ExactRoundSurfaceRecord)roundFace.SurfaceLabel!;
                await Assert.That(exact.Second.Kind).IsEqualTo(BlendSupportKindRecord.Cylinder);
                var surface = SurfaceConverter.ReadSpline(roundFace.Surface!);
                var swapped = exact with { First = exact.Second, Second = exact.First };
                await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(BrepConverter.ReadExactRound(swapped), surface)).IsTrue();
                var wrongSide = exact with { Second = exact.Second with { CenterOffset = -exact.Second.CenterOffset } };
                await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(BrepConverter.ReadExactRound(wrongSide), surface)).IsFalse();
            }
            var torus = (AnalyticSurfaceDefinition.Torus)DatumOperations.GetFaceAnalytic(written, face);
            var expected = round["exact-torus"];
            await SplineSpaceTests.Match([torus.MajorRadius, torus.MinorRadius], expected[6..8], "registered torus radii");
            var axis = DatumOperations.GetFaceAxis(written, face);
            await Assert.That(axis.Origin.OffsetFrom(station).Length).IsLessThan(2e-8);
            await SplineSpaceTests.Match([axis.Direction.X, axis.Direction.Y, axis.Direction.Z], expected[3..6], "registered axis");
            items.Add(new(axis.Origin, axis.Direction));
        }
        var result = RoundItemSpacingOperations.Measure([.. items]);
        List<double> row = [(double)result.Pattern, result.Span, result.IsEven ? 1 : 0, result.Pitch.HasValue ? 1 : 0,
            result.Pitch.GetValueOrDefault(), result.Order.Length, .. result.Order.Select(i => (double)i), result.Gaps.Length];
        foreach (var gap in result.Gaps)
            row.AddRange([gap.Length, gap.Centers.Start.X, gap.Centers.Start.Y, gap.Centers.Start.Z,
                gap.Centers.End.X, gap.Centers.End.Y, gap.Centers.End.Z]);
        row.AddRange([result.OddGaps.Length, .. result.OddGaps.Select(i => (double)i), result.Circle is null ? 0 : 1]);
        await SplineSpaceTests.Match([.. row], spacing["space-odd"], "registered round centers");
    }

    [Test]
    public async Task Should_refuse_an_off_plane_or_reversed_circle_after_placement()
    {
        var (raw, _) = await SolidCoreReference.ReadRecord("round_face_datums",
            "TEDTOOLKIT_ROUND_FACE_DATUMS_REFERENCE", "exact");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(raw));
        var record = BrepConverter.ToRecord(body.Translate(new(1e6, 0, 0)));
        var edge = record.Edges[2];
        var form = (HomogeneousSplineCurveRecord)edge.Curve;
        var point = form.Controls[1];
        // This deviation is well below coordinate-scale rounding at 1e6, but exceeds conic-relative rounding.
        var bad = point with { Numerator = point.Numerator with { Z = point.Numerator.Z + 2e-10 * point.Weight } };
        foreach (var changed in new[] { form with { Controls = form.Controls.SetItem(1, bad) },
            form with { Controls = [.. form.Controls.Reverse()] } })
        {
            var wrong = record with { Edges = record.Edges.SetItem(2, edge with { Curve = changed }) };
            await Assert.That(() => BrepConverter.ToKernel(wrong)).Throws<ArgumentException>();
        }
    }
}
