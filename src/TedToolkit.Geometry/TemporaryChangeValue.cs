// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/geom/object.rs::TemporaryChangeValue.

using System.Runtime.CompilerServices;

namespace TedToolkit.Geometry;

/// <summary>Temporarily changes a caller-owned value and restores the original when disposed.</summary>
/// <typeparam name="T">The value type stored in the caller's location.</typeparam>
/// <remarks>The default comparison uses IEEE equality for floating-point scalars and the default
/// equality comparer for other types. A caller can supply the equality rule for a composite value.</remarks>
public sealed class TemporaryChangeValue<T> : IDisposable where T : struct
{
    private readonly Func<T, T, bool> _same;
    private T _original;
    private T _temporary;

    /// <summary>Creates an empty guard that can be bound with <see cref="Set"/>.</summary>
    public TemporaryChangeValue(Func<T, T, bool>? equals = null) => _same = equals ?? Same;

    /// <summary>Remembers the current value and assigns its temporary replacement.</summary>
    public TemporaryChangeValue(StrongBox<T> target, T temporary, Func<T, T, bool>? equals = null) : this(equals) => Set(target, temporary);

    /// <summary>Gets the location for reading or writing the guarded value, or null when unbound.</summary>
    public StrongBox<T>? Target { get; private set; }

    /// <summary>Gets whether disposal will restore the original value.</summary>
    public bool IsEnabled { get; private set; }

    /// <summary>Binds a new location. Its predecessor retains its current value.</summary>
    public void Set(StrongBox<T> target, T temporary)
    {
        ArgumentNullException.ThrowIfNull(target);
        var current = target.Value;
        if (!_same(current, temporary))
            target.Value = temporary;
        _original = current;
        _temporary = temporary;
        IsEnabled = true;
        Target = target;
    }

    /// <summary>Disables restoration while retaining access to both remembered values.</summary>
    public void Clear() => IsEnabled = false;

    /// <summary>Writes the original value when bound.</summary>
    public void UseOriginalValue()
    {
        if (Target is { } target)
            target.Value = _original;
    }

    /// <summary>Writes the current temporary value when bound.</summary>
    public void UseTemporaryValue()
    {
        if (Target is { } target)
            target.Value = _temporary;
    }

    /// <summary>Replaces the value used by <see cref="UseTemporaryValue"/>.</summary>
    public void SetNewValue(T temporary) => _temporary = temporary;

    /// <summary>Restores the original value when enabled, and releases the guarded location.</summary>
    public void Dispose()
    {
        if (IsEnabled && Target is { } target && !_same(target.Value, _original))
            target.Value = _original;
        Target = null;
        IsEnabled = false;
    }

    private static bool Same(T left, T right)
    {
        // Native PartialEq compares floating-point operands using IEEE equality.
        if (left is double a && right is double b)
            return a == b;
        if (left is float c && right is float d)
            return c == d;
        if (left is Half e && right is Half f)
            return e == f;
        return EqualityComparer<T>.Default.Equals(left, right);
    }
}
