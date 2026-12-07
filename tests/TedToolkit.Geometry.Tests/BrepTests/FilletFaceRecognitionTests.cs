using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class FilletFaceRecognitionTests
{
    [Test]
    [Arguments("rounded-record", "round-default", null, true, false, false)]
    [Arguments("rounded-record", "round-manifold", null, true, true, false)]
    [Arguments("rounded-record", "round-permissive", null, false, false, true)]
    [Arguments("rounded-record", "flat-default", null, true, false, false)]
    [Arguments("rounded-record", "flat-permissive", null, false, true, false)]
    [Arguments("cylinder-record", "cylinder-default", null, true, false, false)]
    [Arguments("cylinder-record", "cylinder-open-axis", SurfaceParameterAxis.U, false, false, false)]
    [Arguments("cylinder-record", "cylinder-closed-axis", SurfaceParameterAxis.V, false, false, false)]
    [Arguments("split-record", "split-default", null, true, false, false)]
    [Arguments("split-record", "split-variable", SurfaceParameterAxis.U, false, false, true)]
    [Arguments("split-record", "split-transverse", SurfaceParameterAxis.V, false, false, false)]
    [Arguments("split-record", "split-no-lamina", null, true, true, false)]
    [Arguments("mixed-record", "unclassified-ribs", SurfaceParameterAxis.U, false, false, true)]
    public async Task Should_match_the_native_face_and_rail_order(string recordName, string name, SurfaceParameterAxis? axis,
        bool tangent, bool manifold, bool radii)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord("fillet_face_recognition",
            "TEDTOOLKIT_FILLET_FACE_RECOGNITION_REFERENCE", recordName);
        var portable = SolidCoreBrepReference.ReadMaterialBody(source, includeRadialUses: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        var native = observations[name];
        var face = new BrepFaceId((int)native[0]);
        var options = new FilletFaceRecognitionOptions(RequireTangentRails: tangent, RequireManifoldRails: manifold, IncludeRadiusRange: radii);
        var result = body.RecognizeFilletFace(face, options, axis);
        await HealingTopologyCases.CompareNumbers(Describe(face, result), native, name);

        if (name is "round-manifold" or "split-variable" or "unclassified-ribs")
        {
            var repeat = BrepOperations.RecognizeFilletFace(portable, face, options, axis);
            await HealingTopologyCases.CompareNumbers(Describe(face, repeat), native, $"portable {name}");
        }
        if (result is { } recognized && axis is { } requested)
            await Assert.That(recognized.RailAxis).IsEqualTo(requested);
    }

    [Test]
    public async Task Should_allow_exact_boundary_rails_and_preserve_source_topology()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 5);
        var options = new FilletFaceRecognitionOptions(RequireTangentRails: false);
        var face = new BrepFaceId(0);
        await Assert.That(body.GetFaceEdgeIds(face).All(id => body.GetEdge(id).Tolerance == 0)).IsTrue();
        var permissive = body.RecognizeFilletFace(face, options);
        await Assert.That(permissive is { Directions: FilletRailDirections.Both, Section: FilletSectionKind.Linear }).IsTrue();
        await Assert.That(body.RecognizeFilletFace(face) is null).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(() => body.RecognizeFilletFace(face, options with { Tolerance = double.NaN })).Throws<ArgumentException>();
        await Assert.That(() => body.RecognizeFilletFace(face, cancellationToken: new(canceled: true))).Throws<OperationCanceledException>();
    }

    private static double[] Describe(BrepFaceId face, BrepFilletRecognition? value) => value is null ? [face.Index, 0] :
        [face.Index, 1, (int)value.Directions, (int)value.Section, (int)value.Law,
            value.ConstantRadius ?? -1, value.ConstantChordLength ?? -1,
            value.EstimatedRadiusRange?.Min ?? -1, value.EstimatedRadiusRange?.Max ?? -1,
            value.MinimumRailEdges.Length, .. value.MinimumRailEdges.Select(id => (double)id.Index),
            value.MaximumRailEdges.Length, .. value.MaximumRailEdges.Select(id => (double)id.Index)];
}
