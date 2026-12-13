using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativePlacedRevolutionWriterTests
{
    private const string Fixture = "native_placed_revolution_write";
    private const string Reference = "TEDTOOLKIT_NATIVE_PLACED_REVOLUTION_WRITE_REFERENCE";

    /// <summary>Preserves the authored label and the separate native spline and trim parameterization.</summary>
    [Test]
    public async Task Should_write_and_reopen_the_capped_placed_revolution_from_the_fixed_native_codec()
    {
        var (solid, _) = await SolidCoreReference.ReadRecord(Fixture, Reference, "placed-body");
        var record = BrepConverter.FromSolidCoreRecord(solid);
        var bytes = BrepConverter.ToSolidCoreNative(record, preserveBoundaries: true).Encode();
        var file = SolidCoreNativeBrepFile.Decode(bytes);

        foreach (var field in new[] { "version", "tolerance", "regions", "shells", "faces", "edges", "vertices" })
            await Assert.That(JsonElement.DeepEquals(solid.GetProperty(field), file.Solid.GetProperty(field)))
                .IsTrue().Because(field);
        await Assert.That(file.Metadata.GetProperty("preserve_boundaries").GetBoolean()).IsTrue();

        var reopened = BrepConverter.FromSolidCoreNative(file);
        var label = (PlacedRevolutionSurfaceRecord)reopened.Faces[0].SurfaceLabel!;
        await Assert.That(label.ProfileParameterFirst).IsFalse();
        var body = BrepConverter.ToKernel(reopened, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(BrepOperations.Measure(reopened).Volume).IsEqualTo(12 * Math.PI).Within(1e-8);
        await Assert.That(bytes.SequenceEqual(BrepConverter.ToSolidCoreNative(reopened, preserveBoundaries: true).Encode())).IsTrue();
    }

    /// <summary>Applies the pinned save path's unit-axis and nonsingular-placement checks.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_nonunit_axis_or_singular_placement(bool singular)
    {
        var (solid, _) = await SolidCoreReference.ReadRecord(Fixture, Reference, "placed-body");
        var record = BrepConverter.FromSolidCoreRecord(solid);
        var wall = record.Faces[0];
        var label = (PlacedRevolutionSurfaceRecord)wall.SurfaceLabel!;
        var invalid = singular
            ? label with { PlacementMatrix = label.PlacementMatrix.SetItem(10, 0) }
            : label with { AxisDirection = new(0, 0, 2) };
        record = record with { Faces = record.Faces.SetItem(0, wall with { SurfaceLabel = invalid }) };

        await Assert.That(() => BrepConverter.ToSolidCoreNative(record)).Throws<ArgumentException>()
            .WithMessageMatching(singular ? "*placement must be nonsingular*" : "*axis must be unit length*");
    }
}
