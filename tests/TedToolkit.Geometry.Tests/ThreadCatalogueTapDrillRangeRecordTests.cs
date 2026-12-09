using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueTapDrillRangeRecordTests
{
    // SolidCore catalogue.rs drill range tests and the saved thread_catalogue_gauges reference.
    [Test]
    [Arguments("M8", null, 6.646835, 6.8)]
    [Arguments("M8", "6H", 6.647, 6.912)]
    [Arguments("M8", "5H6H", 6.647, 6.912)]
    [Arguments("1/4-20 UNC", "2B", 4.9784, 5.2578)]
    [Arguments("Rp 1/2", null, 18.5, 18.631)]
    [Arguments("Rc 1/2", null, 17.806, 18.631)]
    [Arguments("Rc 1/2", "internal", 17.806, 18.631)]
    [Arguments("1/2-14 NPT", "internal", 17.473, 18.320693428571428)]
    public async Task Should_get_the_ordered_portable_drill_range(string designation, string? className, double expectedMinimum, double expectedMaximum)
    {
        ThreadClassRecord? toleranceClass = className is null ? null : new(className, ThreadSideRecord.Internal);
        var found = ThreadCatalogueOperations.TryGetTapDrillRange(designation, out var range, out var refusal, toleranceClass);

        await Assert.That(found).IsTrue().Because(refusal.ToString());
        await Assert.That(range.MinimumMillimetres).IsEqualTo(expectedMinimum).Within(1e-9);
        await Assert.That(range.MaximumMillimetres).IsEqualTo(expectedMaximum).Within(1e-9);
    }

    [Test]
    [Arguments("M8", "6g", ThreadSideRecord.External, ThreadCatalogueRefusalKindRecord.Invalid)]
    [Arguments("Rc 1/2", "6H", ThreadSideRecord.Internal, ThreadCatalogueRefusalKindRecord.ClassNotOffered)]
    [Arguments("R 1/2", "internal", ThreadSideRecord.Internal, ThreadCatalogueRefusalKindRecord.ClassNotOffered)]
    [Arguments("M8", "6H6H", ThreadSideRecord.Internal, ThreadCatalogueRefusalKindRecord.ClassNotOffered)]
    [Arguments("1/4-21 UNC", "6g", ThreadSideRecord.External, ThreadCatalogueRefusalKindRecord.SymbolMismatch)]
    public async Task Should_refuse_the_unavailable_side_class_or_callout(string designation, string className, ThreadSideRecord side,
        ThreadCatalogueRefusalKindRecord expectedRefusal)
    {
        var requested = new ThreadClassRecord(className, side);
        var found = ThreadCatalogueOperations.TryGetTapDrillRange(designation, out var range, out var refusal, requested);

        await Assert.That(found).IsFalse();
        await Assert.That(range.MinimumMillimetres).IsEqualTo(0d);
        await Assert.That(range.MaximumMillimetres).IsEqualTo(0d);
        await Assert.That(refusal.Kind).IsEqualTo(expectedRefusal);
        if (expectedRefusal == ThreadCatalogueRefusalKindRecord.ClassNotOffered)
            await Assert.That(refusal.RequestedClass).IsEqualTo((ThreadClassRecord?)requested);
    }

    [Test]
    public async Task Should_refuse_a_positive_profile_whose_drill_rounds_to_zero()
    {
        var found = ThreadCatalogueOperations.TryGetTapDrillRange("M0.001x0.0005", out var range, out var refusal);

        await Assert.That(found).IsFalse();
        await Assert.That(range.MinimumMillimetres).IsEqualTo(0d);
        await Assert.That(range.MaximumMillimetres).IsEqualTo(0d);
        await Assert.That(refusal.Kind).IsEqualTo(ThreadCatalogueRefusalKindRecord.Invalid);
    }
}
