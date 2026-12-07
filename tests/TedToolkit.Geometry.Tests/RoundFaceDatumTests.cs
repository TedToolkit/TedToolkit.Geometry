// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class RoundFaceDatumTests
{
    private const string Fixture = "round_face_datums";
    private const string Override = "TEDTOOLKIT_ROUND_FACE_DATUMS_REFERENCE";
    private const double Tolerance = 2e-8;

    [Test]
    public async Task Should_read_the_pinned_wire_schema_and_refuse_a_future_geometry_version()
    {
        var (current, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, "current-wire");
        var (future, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "future-wire");
        var bytes = System.Convert.FromHexString(current.GetString()!);
        var file = SolidCoreNativeBrepFile.Decode(bytes);
        await Assert.That(file.Solid.GetProperty("version").GetInt32()).IsEqualTo((int)observations["wire-versions"][0]);
        var record = BrepConverter.FromSolidCoreNative(file);
        await Assert.That(record.Vertices.Single().Point).IsEqualTo(new Coordinate3(2, 3, 4));
        var unsupported = System.Convert.FromHexString(future.GetString()!);
        await Assert.That(() => SolidCoreNativeBrepFile.Decode(unsupported)).Throws<InvalidDataException>();
    }

    [Test]
    public async Task Should_recover_the_certified_round_torus_and_query_its_untrimmed_support()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, "exact");
        var record = BrepConverter.FromSolidCoreRecord(source);
        var face = new BrepFaceId((int)observations["exact-index"].Single());
        var torus = (AnalyticSurfaceDefinition.Torus)DatumOperations.GetFaceAnalytic(record, face);
        var expected = observations["exact-torus"];
        await MatchPoint(torus.Center, ReadPoint(expected), "torus center");
        await MatchVector(torus.Axis, ReadVector(expected, 3), "torus axis");
        await Assert.That(torus.MajorRadius).IsEqualTo(expected[6]).Within(Tolerance);
        await Assert.That(torus.MinorRadius).IsEqualTo(expected[7]).Within(Tolerance);
        var axis = DatumOperations.GetFaceAxis(record, face);
        await MatchPoint(axis.Origin, ReadPoint(observations["exact-axis"]), "axis origin");
        await MatchVector(axis.Direction, ReadVector(observations["exact-axis"], 3), "axis direction");
        await MatchPoint(DatumOperations.GetFaceCenter(record, face), ReadPoint(observations["exact-center"]), "face center");

        foreach (var key in new[] { "exact-outside", "exact-behind-trim" })
        {
            var row = observations[key];
            var target = ReadPoint(row);
            var result = DatumOperations.GetFaceFootAndNormal(record, face, target);
            await MatchPoint(result.Point, ReadPoint(row, 3), key);
            await MatchVector(result.Normal, ReadVector(row, 6), key);
            var tangent = DatumOperations.GetTangentPlane(record, face, target);
            var normalLine = DatumOperations.GetNormalLine(record, face, target);
            await MatchVector(tangent.ZAxis, result.Normal, key);
            await MatchPoint(normalLine.Origin, result.Point, key);
            await MatchVector(normalLine.Direction, result.Normal, key);
        }

        var ambiguity = await Assert.That(() => DatumOperations.GetFaceFootAndNormal(record, face,
            ReadPoint(observations["exact-tube-center"]))).Throws<DatumConstructionException>();
        await Assert.That(ambiguity!.Reason).IsEqualTo(DatumFailure.PointOnAxis);
    }

    [Test]
    public async Task Should_reject_the_torus_datum_when_the_form_does_not_match_the_round_definition()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, "exact");
        var record = BrepConverter.FromSolidCoreRecord(source);
        var face = new BrepFaceId((int)observations["exact-index"].Single());
        var item = record.Faces[face.Index];
        var round = (ExactRoundSurfaceRecord)item.SurfaceLabel!;
        const double wrongRadius = 1.5;
        var changed = round with
        {
            Radius = wrongRadius,
            First = round.First with { CenterOffset = Math.CopySign(wrongRadius, round.First.CenterOffset) },
            Second = round.Second with { CenterOffset = Math.CopySign(wrongRadius, round.Second.CenterOffset) },
        };
        var invalid = record with { Faces = record.Faces.SetItem(face.Index, item with { SurfaceLabel = changed }) };
        await Assert.That(() => DatumOperations.GetFaceAnalytic(invalid, face)).Throws<ArgumentException>();

        var raw = JsonNode.Parse(source.GetRawText())!;
        var supports = raw["faces"]![face.Index]!["surface"]!["definition"]!["exact_round"]!["supports"]!.AsArray();
        var revolved = supports.Select(support => support!["Nurbs"]!["revolution"]).Single(item => item is not null)!;
        revolved["radius"] = revolved["radius"]!.GetValue<double>() + 0.2;
        await Assert.That(() => BrepConverter.FromSolidCoreRecord(JsonSerializer.SerializeToElement(raw))).Throws<InvalidDataException>();
    }

    [Test]
    public async Task Should_project_to_the_retained_procedural_blend_and_match_the_native_chart()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, "procedural");
        var record = BrepConverter.FromSolidCoreRecord(source);
        var face = new BrepFaceId((int)observations["procedural-index"].Single());
        var support = BrepOperations.GetFaceSurface(record, face);
        await Assert.That(support.ProceduralBlend).IsNotNull();
        var missing = await Assert.That(() => DatumOperations.GetFaceAnalytic(record, face)).Throws<DatumConstructionException>();
        await Assert.That(missing!.Reason).IsEqualTo(DatumFailure.NotAnalytic);
        await Assert.That(missing.Face).IsEqualTo(face);

        var seed = new Point2d(support.Domain.U.Midpoint, support.Domain.V.Midpoint);
        foreach (var key in new[] { "procedural-middle", "procedural-first", "procedural-last" })
        {
            var row = observations[key];
            var target = ReadPoint(row);
            var result = DatumOperations.GetFaceFootAndNormal(record, face, target);
            await MatchPoint(result.Point, ReadPoint(row, 3), key);
            await MatchVector(result.Normal, ReadVector(row, 6), key);
            await Assert.That(support.TryGetClosestPoint(target, seed, out var foot)).IsTrue().Because(key);
            await Assert.That(foot.Parameters.X).IsEqualTo(row[9]).Within(Tolerance).Because(key);
            await Assert.That(foot.Parameters.Y).IsEqualTo(row[10]).Within(Tolerance).Because(key);
            await Assert.That(foot.Distance).IsEqualTo(row[11]).Within(Tolerance).Because(key);
            var (position, du, dv) = support.EvaluateWithDerivatives(foot.Parameters);
            await MatchPoint(foot.Position, position, key);
            var offset = target.OffsetFrom(position);
            await Assert.That(Math.Abs(offset.Dot(du))).IsLessThan(Tolerance * du.Length).Because(key);
            await Assert.That(Math.Abs(offset.Dot(dv))).IsLessThan(Tolerance * dv.Length).Because(key);
        }
    }

    [Test]
    public async Task Should_match_the_native_second_partials_of_the_archived_procedural_face()
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(Fixture, Override, "procedural");
        var record = BrepConverter.FromSolidCoreRecord(source);
        var face = new BrepFaceId((int)observations["procedural-index"].Single());
        var blend = BrepOperations.GetFaceSurface(record, face).ProceduralBlend!;
        foreach (var key in new[] { "procedural-middle-jet", "procedural-first-jet", "procedural-last-jet" })
        {
            var row = observations[key];
            await Assert.That(blend.TryEvaluateJet(row[0], row[1], out var jet)).IsTrue().Because(key);
            await MatchPoint(jet.Position, ReadPoint(row, 2), key);
            await MatchVector(jet.DerivativeU, ReadVector(row, 5), key);
            await MatchVector(jet.DerivativeV, ReadVector(row, 8), key);
            await MatchVector(jet.DerivativeUU, ReadVector(row, 11), key);
            await MatchVector(jet.DerivativeUV, ReadVector(row, 14), key);
            await MatchVector(jet.DerivativeVV, ReadVector(row, 17), key);
        }
    }

    private static Point3d ReadPoint(double[] row, int index = 0) => new(row[index], row[index + 1], row[index + 2]);
    private static Vector3d ReadVector(double[] row, int index) => new(row[index], row[index + 1], row[index + 2]);

    private static async Task MatchPoint(Point3d actual, Point3d expected, string label) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(Tolerance).Because(label);

    private static async Task MatchVector(Vector3d actual, Vector3d expected, string label) =>
        await Assert.That(actual.Subtract(expected).Length).IsLessThan(Tolerance).Because(label);
}
