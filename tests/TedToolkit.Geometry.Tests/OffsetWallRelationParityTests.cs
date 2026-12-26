using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

// Adapts the retained-definition cases in surface/offset_wall_tests.rs::defined_thickness.
internal sealed class OffsetWallRelationParityTests
{
    private static readonly BrepFaceId Face = new(0);

    [Test]
    public async Task Should_keep_the_analytic_answer_and_refuse_a_disagreeing_reading()
    {
        var plate = BrepPrimitives.CreateBox(default, 10, 10, 4);
        var relation = plate.GetOffsetWallRelation(Face, plate, new(1), 4.001, .01)
            ?? throw new InvalidOperationException("The aligned planes define a wall.");
        await Assert.That(relation.Proof).IsEqualTo(BrepOffsetWallProof.Analytic);
        await Assert.That(relation.Thickness).IsEqualTo(4d);
        await Assert.That(relation.Bound).IsEqualTo(0d);
        await Assert.That(plate.GetOffsetWallRelation(Face, plate, new(1), 4.02, .01)).IsNull();
    }

    [Test]
    public async Task Should_use_the_proved_normal_sense_of_the_common_basis_instead_of_the_closest_reading()
    {
        var basis = Patch(0);
        var outside = Defined(basis, 2, 2);
        var same = Defined(Patch(0), .01, .01);
        var below = Defined(basis.ReverseU(), .01, -.01, reverse: true);
        var above = Defined(basis.ReverseU(), -.01, .01, reverse: true);
        var swapped = Defined(basis.SwapUV(), .01, -.01, swap: true);
        var near = Exact(same, 1.99);
        await Assert.That(near).IsEqualTo(1.99).Within(1e-12);
        await Assert.That(Exact(below, 2.01)).IsEqualTo(2.01).Within(1e-12);
        await Assert.That(Exact(above, 1.99)).IsEqualTo(1.99).Within(1e-12);
        await Assert.That(Exact(swapped, 2.01)).IsEqualTo(2.01).Within(1e-12);
        await Assert.That(outside.GetOffsetWallRelation(Face, same, Face, 2.01, .005)).IsNull();
        await Assert.That(outside.GetOffsetWallRelation(Face, below, Face, 1.99, .005)).IsNull();

        double Exact(Brep other, double measurement)
        {
            var relation = outside.GetOffsetWallRelation(Face, other, Face, measurement, .005);
            return relation is { Proof: BrepOffsetWallProof.Definition, Bound: > 0 and < .005 } proof ? proof.Thickness : -1;
        }
    }

    [Test]
    public async Task Should_verify_a_kept_definition_and_charge_its_full_claim_in_either_order_through_ops()
    {
        var basis = Patch(0);
        var bottom = BrepPrimitives.CreateSurfaceSheet(basis);
        var top = Defined(basis, 2, 2, allowance: .01);
        var body = BrepConverter.ToRecord(bottom);
        var other = BrepConverter.ToRecord(top);
        var first = BrepOperations.GetOffsetWallRelation(body, Face, other, Face, 2, .04)
            ?? throw new InvalidOperationException("A certified offset should supply a definition.");
        var reverse = BrepOperations.GetOffsetWallRelation(other, Face, body, Face, 2, .04);
        await Assert.That(first.Proof).IsEqualTo(BrepOffsetWallProof.Definition);
        await Assert.That(first.Thickness).IsEqualTo(2d);
        await Assert.That(first.Bound).IsEqualTo(.01);
        await Assert.That(reverse == first).IsTrue();
        await Assert.That(top.GetOffsetWallRelation(Face, bottom, Face, 2, .001)).IsNull();
        var invalid = Defined(basis, 2, 2.1, allowance: .001);
        await Assert.That(invalid.GetOffsetWallRelation(Face, bottom, Face, 2, .2)).IsNull();
    }

    [Test]
    public async Task Should_certify_a_measured_pair_on_different_bases_only_within_its_chart_and_budget()
    {
        var shifted = Defined(Patch(1e-6), .01, .010001);
        var compared = Defined(Patch(0), 2, 2);
        var fit = compared.GetOffsetWallRelation(Face, shifted, Face, 1.99, .005)
            ?? throw new InvalidOperationException("The retained forms support an independent chart certificate.");
        await Assert.That(fit.Proof).IsEqualTo(BrepOffsetWallProof.Certified);
        await Assert.That(fit.Thickness).IsEqualTo(1.99);
        await Assert.That(fit.Bound).IsGreaterThanOrEqualTo(2e-5);
        await Assert.That(fit.Bound).IsLessThanOrEqualTo(.005);
        await Assert.That(compared.GetOffsetWallRelation(Face, shifted, Face, 2.01, .005)).IsNull();
        await Assert.That(shifted.GetOffsetWallRelation(Face, compared, Face, 1.99, .005)).IsNull();
        var displaced = Defined(Patch(1e-6), .01, .010501, allowance: .002);
        await Assert.That(compared.GetOffsetWallRelation(Face, displaced, Face, 1.99, .02)).IsNull();
    }

    [Test]
    public async Task Should_use_the_chart_certificate_for_an_imported_net_and_reject_a_larger_deviation()
    {
        var wall = BrepPrimitives.CreateSurfaceSheet(Patch(0));
        var candidate = BrepPrimitives.CreateSurfaceSheet(Patch(-2.003));
        var proof = wall.GetOffsetWallRelation(Face, candidate, Face, 2, .04)
            ?? throw new InvalidOperationException("The imported net is within the offset budget.");
        await Assert.That(proof.Proof).IsEqualTo(BrepOffsetWallProof.Certified);
        await Assert.That(proof.Thickness).IsEqualTo(2d);
        await Assert.That(proof.Bound).IsGreaterThan(.0029);
        await Assert.That(proof.Bound).IsLessThanOrEqualTo(.04);
        await Assert.That(wall.GetOffsetWallRelation(Face, candidate, Face, 2, .001)).IsNull();
        await Assert.That(() => wall.GetOffsetWallRelation(Face, candidate, Face, 0, .01)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => wall.GetOffsetWallRelation(Face, candidate, Face, 1, double.PositiveInfinity))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => wall.GetOffsetWallRelation(Face, candidate, Face, 2, .01, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static Brep Defined(BSplineSurface basis, double distance, double elevation, bool reverse = false,
        bool swap = false, double allowance = 1e-5)
    {
        var form = Patch(elevation);
        if (reverse)
            form = form.ReverseU();
        if (swap)
            form = form.SwapUV();
        return BrepPrimitives.CreateSurfaceSheetCore(form, null, new OffsetFaceDefinition(basis, distance, allowance),
            Brep.DefaultTolerance, false, null, out _);
    }

    private static BSplineSurface Patch(double z)
    {
        var net = new Point3d[16];
        for (var i = 0; i < 4; i++)
            for (var j = 0; j < 4; j++)
                net[4 * i + j] = new(40 * i / 3d, 20 * j / 3d, z);
        double[] knots = [0, 0, 0, 0, 1, 1, 1, 1];
        return new(3, 3, net, knots, knots);
    }
}
