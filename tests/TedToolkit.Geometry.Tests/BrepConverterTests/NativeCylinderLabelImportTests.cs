// Adapts solidcore/src/surface/face_surface/tests.rs's labeled-cylinder regressions. See NOTICE.

using System.Text.Json;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class NativeCylinderLabelImportTests
{
    /// <summary>Drops a claimed radius contradicted by the held spline and keeps the complete native geometry and trims.</summary>
    [Test]
    [Arguments(.75)]
    [Arguments(1.25)]
    public async Task Should_drop_native_cylinder_label_when_held_net_refutes_its_radius(double radiusFactor)
    {
        var (source, original, wall) = await ReadArchivedCylinder();
        var cylinder = (CylinderSurfaceRecord)original.Faces[wall].SurfaceLabel!;

        // The input is a source-shaped mutation of the captured cylinder's label alone.
        var changed = Revise(source, wall, label => label["radius"] = cylinder.Radius * radiusFactor);
        var restored = BrepConverter.FromSolidCoreNative(changed);

        await Assert.That(restored.Faces[wall].SurfaceLabel).IsNull();
        await CheckGeometry(restored, original, wall);
    }

    /// <summary>Preserves a cylinder whose origin moved along its axis and one whose radial difference is within rounding.</summary>
    [Test]
    [Arguments(-10d, false)]
    [Arguments(0d, true)]
    public async Task Should_keep_native_cylinder_label_when_held_net_does_not_refute_its_radius(double axialShift, bool stepRadius)
    {
        var (source, original, wall) = await ReadArchivedCylinder();
        var cylinder = (CylinderSurfaceRecord)original.Faces[wall].SurfaceLabel!;
        var z = cylinder.Frame.Origin.Z + axialShift;
        var radius = stepRadius ? Math.BitIncrement(cylinder.Radius) : cylinder.Radius;
        var changed = Revise(source, wall, label =>
        {
            label["frame"]!["origin"]![2] = z;
            label["radius"] = radius;
        });
        var restored = BrepConverter.FromSolidCoreNative(changed);

        var adopted = (CylinderSurfaceRecord)restored.Faces[wall].SurfaceLabel!;
        await Assert.That(adopted).IsEqualTo(cylinder with
        {
            Radius = radius,
            Frame = cylinder.Frame with { Origin = cylinder.Frame.Origin with { Z = z } },
        });
        await CheckGeometry(restored, original, wall);
    }

    private static async Task<(SolidCoreNativeBrepFile Source, BrepRecord Original, int Wall)> ReadArchivedCylinder()
    {
        var (wire, _) = await SolidCoreReference.ReadRecord("native_binary_brep", "TEDTOOLKIT_NATIVE_BINARY_BREP_REFERENCE", "cylinder-wire");
        var source = SolidCoreNativeBrepFile.Decode(System.Convert.FromHexString(wire.GetString()!));
        var wall = source.Solid.GetProperty("faces").EnumerateArray().Select((face, index) => (face, index))
            .Single(item => item.face.GetProperty("surface").GetProperty("kind").GetString() == "cylinder").index;
        var original = BrepConverter.FromSolidCoreNative(source);

        await Assert.That(original.Faces[wall].SurfaceLabel).IsTypeOf<CylinderSurfaceRecord>();
        return (source, original, wall);
    }

    private static SolidCoreNativeBrepFile Revise(SolidCoreNativeBrepFile source, int wall, Action<JsonObject> edit)
    {
        var payload = JsonNode.Parse(source.Payload.GetRawText())!;
        edit((JsonObject)payload["solid"]!["faces"]![wall]!["surface"]!);
        return SolidCoreNativeBrepFile.FromPayload(JsonSerializer.SerializeToElement(payload));
    }

    private static async Task CheckGeometry(BrepRecord restored, BrepRecord original, int wall)
    {
        await Assert.That(JsonSerializer.Serialize(restored with
        {
            Faces = restored.Faces.SetItem(wall, restored.Faces[wall] with { SurfaceLabel = original.Faces[wall].SurfaceLabel }),
        })).IsEqualTo(JsonSerializer.Serialize(original));
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((3, 3, 2));
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(12 * Math.PI).Within(1e-6);
    }
}
