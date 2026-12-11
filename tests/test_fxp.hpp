#pragma once

#include "../impl/fxp.hpp"

namespace SaturnMath::Tests
{
    using namespace SaturnMath::Types;

    /**
     * @brief Comprehensive static assertion tests for the Fxp class
     *
     * This file contains compile-time tests for the Fxp (fixed-point) class.
     * All tests are performed using static_assert, ensuring that the
     * functionality is verified at compile time.
     *
     * Test coverage includes:
     * - Construction and initialization
     * - Basic arithmetic operations
     * - Comparison operators
     * - Bit operations
     * - Type conversion
     * - Advanced arithmetic (rounding, abs, etc.)
     * - Mixed-type arithmetic
     * - Edge cases (division by zero, overflow)
     * - Precision modes
     * - Small value handling
     * - Rounding behavior consistency
     * - Boundary value analysis
     *
     * The tests in this file serve multiple purposes:
     * 1. Verification: Ensure the Fxp class behaves correctly across all operations
     * 2. Documentation: Demonstrate expected behavior through concrete examples
     * 3. Regression testing: Prevent future changes from breaking existing functionality
     * 4. Edge case handling: Verify correct behavior in extreme or unusual situations
     */
    struct FxpTests
    {
        // Construction and conversion tests
        static constexpr void TestConstruction()
        {
            // Default constructor should initialize to zero
            constexpr Fxp a;
            static_assert(a == 0, "Default constructor should initialize to zero");

            // Construction from int16_t
            constexpr Fxp b(5);
            static_assert(b == 5, "Construction from int16_t should work");

            // Construction from float at compile time
            constexpr Fxp c = 3.14159;
            static_assert(c > 3 && c < 4, "Construction from float should work");

            // Copy constructor
            constexpr Fxp d = b;
            static_assert(d == b, "Copy constructor should work");

            // Min and Max values
            static_assert(Fxp::MinValue() < 0, "MinValue should be negative");
            static_assert(Fxp::MaxValue() > 0, "MaxValue should be positive");
            static_assert(Fxp::MinValue() < Fxp::MaxValue(), "MinValue should be less than MaxValue");

            // Test Zero() static method
            constexpr Fxp zero = Fxp::Zero();
            static_assert(zero.RawValue() == 0, "Zero() should return 0");

            // Test consteval construction from integer
            constexpr Fxp five = 5;
            static_assert(five.RawValue() == (5 << 16), "Construction from integer should shift correctly");

            // Test consteval construction from float
            constexpr Fxp two_point_five = 2.5f;
            static_assert(two_point_five.RawValue() == (int32_t)(2.5 * 65536.0), "Construction from float should work");

            // Test BuildRaw
            constexpr Fxp raw = Fxp::BuildRaw(0x00050000);
            static_assert(raw.RawValue() == 0x00050000, "BuildRaw should return raw value");
        }

        // Conversion tests
        static constexpr void TestConversion()
        {
            // Test conversion from integral
            constexpr Fxp from_int(10);
            static_assert(from_int.RawValue() == (10 << 16), "Convert from int should work");

            // Test conversion from floating-point
            constexpr Fxp from_float(3.14);
            static_assert(from_float.RawValue() == (int32_t)(3.14 * 65536.0), "Convert from float should work");

            // Test conversion between formats
            constexpr FixedPoint<16, 16> fxp16(10);
            constexpr FixedPoint<24, 8> hfxp = FixedPoint<24, 8>::ConvertUnchecked(fxp16);
            static_assert(hfxp.RawValue() == (10 << 8), "Convert between formats should work");
        }

        // Basic arithmetic tests
        static constexpr void TestArithmetic()
        {
            constexpr Fxp a(5);
            constexpr Fxp b(2);

            // Addition
            static_assert(a + b == 7, "Addition should work");

            // Subtraction
            static_assert(a - b == 3, "Subtraction should work");

            // Multiplication
            static_assert(a * b == 10, "Multiplication should work");

            // Division
            static_assert(a / b == 2.5, "Division should work");

            // Modulo
            static_assert(a % b == 1, "Modulo should work");

            // Negation
            static_assert(-a == -5, "Negation should work");

            // Runtime-style arithmetic tests
            constexpr Fxp a2(10);
            constexpr Fxp b2(5);

            // Addition
            constexpr Fxp sum = a2 + b2;
            static_assert(sum.RawValue() == ((10 + 5) << 16), "Addition should work with Convert");

            // Subtraction
            constexpr Fxp diff = a2 - b2;
            static_assert(diff.RawValue() == ((10 - 5) << 16), "Subtraction should work with Convert");

            // Compound assignment
            constexpr auto TestCompound = []()
            {
                Fxp x(5);
                x += 2;
                if (x != 7) return false;

                x -= 3;
                if (x != 4) return false;

                x *= 2;
                if (x != 8) return false;

                x /= 4;
                if (x != 2) return false;

                x %= 1.5;
                if (x != 0.5) return false;

                return true;
            };
            static_assert(TestCompound(), "Compound assignment operators should work");
        }

        // Multiplication tests
        static constexpr void TestMultiplication()
        {
            constexpr Fxp a(4);
            constexpr Fxp b(3);
            constexpr Fxp product = a * b;
            static_assert(product.RawValue() == ((4 * 3) << 16), "Multiplication should work");
        }

        // Division tests
        static constexpr void TestDivision()
        {
            constexpr Fxp a(10);
            constexpr Fxp b(2);
            constexpr Fxp quotient = a / b;
            static_assert(quotient.RawValue() == ((10 / 2) << 16), "Division should work");
        }

        // Mixed format operations tests
        static constexpr void TestMixedOperations()
        {
            constexpr FixedPoint<16, 16> fxp(10);
            constexpr FixedPoint<24, 8> hfxp(5);

            // Multiplication: HFxp * Fxp -> HFxp
            constexpr FixedPoint<24, 8> mul_result = hfxp * fxp;
            static_assert(mul_result.RawValue() == ((10 * 5) << 8), "Mixed multiplication should work");

            // Division: HFxp / Fxp -> HFxp
            constexpr FixedPoint<24, 8> div_result = hfxp / fxp;
            static_assert(div_result.RawValue() == 128, "Mixed division should work (5/10 = 0.5 in 24.8)");

            // Test division between formats that caused issues (2.30 and 8.24)
            constexpr FixedPoint<2, 30> fxp230 = 1.0;
            constexpr FixedPoint<8, 24> fxp824 = 2.0;
            constexpr FixedPoint<2, 30> div_result_230_824 = fxp230 / fxp824;
            // 1.0 / 2.0 = 0.5 in 2.30 format
            static_assert(div_result_230_824.RawValue() == (int32_t)(0.5 * (1 << 30)), "2.30 / 8.24 division should work");

            // Test division: 1.0 (2.30) / 2.0 (16.16) -> 2.30
            constexpr FixedPoint<2, 30> fxp230_one = 1.0;
            constexpr FixedPoint<16, 16> fxp1616_two = 2.0;
            constexpr FixedPoint<2, 30> div_result_230_1616 = fxp230_one / fxp1616_two;
            // 1.0 / 2.0 = 0.5 in 2.30 format
            static_assert(div_result_230_1616.RawValue() == (int32_t)(0.5 * (1 << 30)), "2.30 / 16.16 division should work");

            // Test division: 1.0 (2.30) / 0.95 (16.16) -> 2.30
            constexpr FixedPoint<2, 30> fxp230_one2 = 1.0;
            constexpr FixedPoint<16, 16> fxp1616_095 = 0.95;
            constexpr FixedPoint<2, 30> div_result_230_1616_095 = fxp230_one2 / fxp1616_095;
            // 1.0 / 0.95 ≈ 1.0526 in 2.30 format
            // Use tolerance due to float conversion imprecision (0.95 in 16.16 has limited precision)
            constexpr double expected = 1.0 / 0.95;
            constexpr int32_t expected_raw = (int32_t)(expected * (1 << 30));
            constexpr int32_t actual_raw = div_result_230_1616_095.RawValue();
            constexpr int32_t diff = (expected_raw > actual_raw) ? (expected_raw - actual_raw) : (actual_raw - expected_raw);
            // Tolerance of 1M in raw is ~0.001 in actual value for 2.30 format
            static_assert(diff < 1000000, "2.30 / 16.16 division with 0.95 should work within tolerance");
        }

        // Comprehensive format combinations tests
        static constexpr void TestComprehensiveFormats()
        {
            // 8.24 / 12.20 -> 8.24
            constexpr FixedPoint<8, 24> c824(100.0);
            constexpr FixedPoint<12, 20> d1220(25.0);
            constexpr FixedPoint<8, 24> div824 = c824 / d1220;
            static_assert(div824.RawValue() == (int32_t)(4.0 * (1 << 24)), "8.24 / 12.20 should equal 4.0");

            // 22.10 / 24.8 -> 22.10
            constexpr FixedPoint<22, 10> g2210(1000.0);
            constexpr FixedPoint<24, 8> h248(100.0);
            constexpr FixedPoint<22, 10> div2210 = g2210 / h248;
            static_assert(div2210.RawValue() == (int32_t)(10.0 * (1 << 10)), "22.10 / 24.8 should equal 10.0");

            // 12.20 / 8.24 -> 12.20
            constexpr FixedPoint<12, 20> i1220(16.0);
            constexpr FixedPoint<8, 24> j824(4.0);
            constexpr FixedPoint<12, 20> div1220 = i1220 / j824;
            static_assert(div1220.RawValue() == (int32_t)(4.0 * (1 << 20)), "12.20 / 8.24 should equal 4.0");

            // 20.12 / 16.16 -> 20.12
            constexpr FixedPoint<20, 12> k2012(200.0);
            constexpr FixedPoint<16, 16> l1616(10.0);
            constexpr FixedPoint<20, 12> div2012 = k2012 / l1616;
            static_assert(div2012.RawValue() == (int32_t)(20.0 * (1 << 12)), "20.12 / 16.16 should equal 20.0");
        }

        // Comparison tests
        static constexpr void TestComparisons()
        {
            // Test values
            constexpr Fxp a(5);
            constexpr Fxp b(2);
            constexpr Fxp c(5);
            constexpr Fxp zero;
            constexpr Fxp negative(-3);
            constexpr Fxp maxValue = Fxp::MaxValue();
            constexpr Fxp minValue = Fxp::MinValue();
            constexpr Fxp fractional(2.75);
            constexpr Fxp negativeFractional(-1.25);

            // Basic equality tests
            static_assert(a == c, "Equality operator should work with equal values");
            static_assert(a != b, "Inequality operator should work with different values");
            static_assert(!(a == b), "Equality operator should return false for different values");
            static_assert(!(a != c), "Inequality operator should return false for equal values");

            // Self equality
            static_assert(a == a, "Equality operator should work with self-comparison");
            static_assert(!(a != a), "Inequality operator should return false for self-comparison");

            // Zero comparisons
            static_assert(zero == 0, "Zero equality with integer literal should work");
            static_assert(zero == 0.0, "Zero equality with float literal should work");
            static_assert(zero != 1, "Zero inequality with integer literal should work");
            static_assert(a != zero, "Inequality with zero should work");
            static_assert(zero < a, "Zero less than positive value should work");
            static_assert(zero > negative, "Zero greater than negative value should work");

            // Greater/less than
            static_assert(a > b, "Greater than operator should work with different values");
            static_assert(b < a, "Less than operator should work with different values");
            static_assert(!(a < b), "Less than operator should return false when greater");
            static_assert(!(b > a), "Greater than operator should return false when less");
            static_assert(!(a > a), "Greater than operator should return false with equal values");
            static_assert(!(a < a), "Less than operator should return false with equal values");

            // Greater/less than or equal
            static_assert(a >= c, "Greater than or equal operator should work with equal values");
            static_assert(a <= c, "Less than or equal operator should work with equal values");
            static_assert(a >= b, "Greater than or equal operator should work with greater values");
            static_assert(b <= a, "Less than or equal operator should work with lesser values");
            static_assert(!(b >= a), "Greater than or equal operator should return false when less");
            static_assert(!(a <= b), "Less than or equal operator should return false when greater");

            // Negative value comparisons
            static_assert(negative < zero, "Negative less than zero should work");
            static_assert(negative < a, "Negative less than positive should work");
            static_assert(a > negative, "Positive greater than negative should work");
            static_assert(negative != a, "Negative not equal to positive should work");

            // Min/Max value comparisons
            static_assert(minValue < maxValue, "MinValue less than MaxValue should work");
            static_assert(minValue < zero, "MinValue less than zero should work");
            static_assert(maxValue > zero, "MaxValue greater than zero should work");
            static_assert(minValue <= minValue, "MinValue less than or equal to itself should work");
            static_assert(maxValue >= maxValue, "MaxValue greater than or equal to itself should work");

            // Fractional value comparisons
            static_assert(fractional > b, "Fractional greater than integer should work");
            static_assert(fractional < a, "Fractional less than integer should work");
            static_assert(fractional != 3, "Fractional not equal to integer should work");
            static_assert(fractional == 2.75, "Fractional equal to float should work");
            static_assert(negativeFractional < zero, "Negative fractional less than zero should work");
            static_assert(negativeFractional > minValue, "Negative fractional greater than MinValue should work");

            // Comparisons with float literals (Fxp on left)
            static_assert(a > 4.5, "Fxp > float comparison should work");
            static_assert(a < 5.5, "Fxp < float comparison should work");
            static_assert(a == 5.0, "Fxp == float comparison should work");
            static_assert(a != 6.0, "Fxp != float comparison should work");
            static_assert(a >= 5.0, "Fxp >= float comparison should work with equal values");
            static_assert(a <= 5.0, "Fxp <= float comparison should work with equal values");
            static_assert(a >= 4.5, "Fxp >= float comparison should work with greater values");
            static_assert(a <= 5.5, "Fxp <= float comparison should work with lesser values");

            // Comparisons with float literals (float on left) - only works at compile-time
            static_assert(4.5 < a, "float < Fxp comparison should work at compile-time");
            static_assert(5.5 > a, "float > Fxp comparison should work at compile-time");
            static_assert(5.0 == a, "float == Fxp comparison should work at compile-time");
            static_assert(6.0 != a, "float != Fxp comparison should work at compile-time");
            static_assert(5.0 >= a, "float >= Fxp comparison should work with equal values at compile-time");
            static_assert(5.0 <= a, "float <= Fxp comparison should work with equal values at compile-time");
            static_assert(5.5 >= a, "float >= Fxp comparison should work with greater values at compile-time");
            static_assert(4.5 <= a, "float <= Fxp comparison should work with lesser values at compile-time");

            // Runtime-style comparison tests
            constexpr FixedPoint<16, 16> a2(10);
            constexpr FixedPoint<16, 16> b2(5);
            constexpr FixedPoint<16, 16> c2(10);

            static_assert(a2 > b2, "Greater than should work with Convert");
            static_assert(b2 < a2, "Less than should work with Convert");
            static_assert(a2 >= b2, "Greater than or equal should work with Convert");
            static_assert(b2 <= a2, "Less than or equal should work with Convert");
            static_assert(a2 == c2, "Equality should work with Convert");
            static_assert(a2 != b2, "Inequality should work with Convert");

            /**
             * @note Runtime comparison limitation:
             * When comparing non-Fxp values (like float/int) with Fxp values at runtime,
             * the comparison will not work if the non-Fxp value is on the left side.
             *
             * Example that will NOT work at runtime:
             *   float x = GetRuntimeValue();
             *   Fxp y(5);
             *   if (x < y) { ... }  // COMPILE ERROR
             *
             * The key point is that the ORDER MATTERS:
             *   This works: fxpValue > 40.0  (Fxp on left side)
             *   This fails: 40.0 < fxpValue  (Fxp on right side)
             *
             * Solutions:
             * 1. Use the Convert method for runtime values:
             *   float x = GetRuntimeValue();
             *   Fxp convertedX = Fxp::Convert(x);
             *   if (convertedX < y) { ... }  // Works fine
             *
             * 2. Flip the comparison if possible:
             *   if (y > x) { ... }  // Works fine
             *   if (y > 40.0) { ... }  // Works fine
             *
             * This limitation only affects the 4 comparison operators (<, >, <=, >=)
             * when a non-Fxp value is on the left side at runtime.
             */

             // Precise fractional comparisons
            static_assert(Fxp(2.5) > Fxp(2.25), "Fractional comparison should work with close values");
            static_assert(Fxp(2.5) < Fxp(2.75), "Fractional comparison should work with close values");
            static_assert(Fxp(2.5) == Fxp(2.5), "Fractional equality should work with identical values");
            // Due to fixed-point precision limitations, very small differences might not be detectable
            // The smallest representable difference is 1/65536 ≈ 0.0000152587
            static_assert(Fxp(2.5) != Fxp(2.51), "Fractional inequality should detect differences above precision limit");

            // Mixed comparison with integers (integer on left) - only works at compile-time
            static_assert(5 == a, "Integer == Fxp comparison should work at compile-time");
            static_assert(4 != c, "Integer != Fxp comparison should work at compile-time");
            static_assert(6 > b, "Integer > Fxp comparison should work at compile-time");
            static_assert(1 < a, "Integer < Fxp comparison should work at compile-time");
            static_assert(5 >= c, "Integer >= Fxp comparison should work with equal values at compile-time");
            static_assert(2 <= b, "Integer <= Fxp comparison should work with equal values at compile-time");
            static_assert(6 >= b, "Integer >= Fxp comparison should work with greater values at compile-time");
            static_assert(1 <= a, "Integer <= Fxp comparison should work with lesser values at compile-time");

            /**
             * @note Runtime comparison with integers:
             * Similar to float comparisons, when comparing integers with Fxp values at runtime,
             * the comparison will not work if the integer is on the left side.
             *
             * Example that will NOT work at runtime:
             *   int x = GetRuntimeValue();
             *   Fxp y(5);
             *   if (x < y) { ... }  // COMPILE ERROR
             *
             * The key point is that the ORDER MATTERS:
             *   This works: fxpValue > 42  (Fxp on left side)
             *   This fails: 42 < fxpValue  (Fxp on right side)
             *
             * Solutions:
             * 1. Use the Convert method for runtime values:
             *   int x = GetRuntimeValue();
             *   Fxp convertedX = Fxp::Convert(x);
             *   if (convertedX < y) { ... }  // Works fine
             *
             * 2. Flip the comparison if possible:
             *   if (y > x) { ... }  // Works fine
             *   if (y > 42) { ... }  // Works fine
             */

             // Transitive property tests
            constexpr Fxp d(7);
            static_assert(a < d && b < a && b < d, "Transitive property should hold for less than");
            static_assert(d > a && a > b && d > b, "Transitive property should hold for greater than");

            // Integer operand tests (integer on left) - only works at compile-time
            static_assert(3 + a == 8, "Integer + Fxp addition should work at compile-time");
            static_assert(5 - b == 3, "Integer - Fxp subtraction should work at compile-time");
            static_assert(3 * a == 15, "Integer * Fxp multiplication should work at compile-time");
            static_assert(10 / b == 5, "Integer / Fxp division should work at compile-time");
            static_assert(11 % a == 1, "Integer % Fxp modulo should work at compile-time");
        }

        // Bit operations tests
        static constexpr void TestBitOperations()
        {
            constexpr Fxp a(4);

            // Shift left
            static_assert(a << 1 == 8, "Left shift should work");

            // Shift right
            static_assert(a >> 1 == 2, "Right shift should work");

            // Compound shift
            constexpr auto TestCompoundShift = []()
            {
                Fxp x(4);
                x <<= 2;
                if (x != 16) return false;

                x >>= 3;
                if (x != 2) return false;

                return true;
            };
            static_assert(TestCompoundShift(), "Compound shift operators should work");
        }

        // Conversion tests
        static constexpr void TestTypeConversion()
        {
            constexpr Fxp a(5.75);

            // Convert to int (truncation)
            static_assert(a.As<int>() == 5, "Conversion to int should truncate");

            // Convert to float
            constexpr auto TestFloatConversion = []()
            {
                Fxp x(5.75);
                float f = x.As<float>();
                // Allow small epsilon for floating point comparison
                return f > 5.74 && f < 5.76;
            };
            static_assert(TestFloatConversion(), "Conversion to float should be accurate");
        }

        // Advanced arithmetic tests
        static constexpr void TestAdvancedArithmetic()
        {
            constexpr Fxp a(5.5);
            constexpr Fxp b(-3.25);

            // Absolute value
            static_assert(a.Abs() == a, "Abs of positive should be unchanged");
            static_assert(b.Abs() == -b, "Abs of negative should be positive");

            // Floor
            static_assert(a.Floor() == 5, "Floor should round down");
            static_assert(b.Floor() == -4, "Floor of negative should round down");

            // Ceiling
            static_assert(a.Ceil() == 6, "Ceiling should round up");
            static_assert(b.Ceil() == -3, "Ceiling of negative should round up");

            // Round
            static_assert(a.Round() == 6, "Round should round to nearest");
            static_assert(b.Round() == -3, "Round of negative should round to nearest");

            // Fractional part
            static_assert(a.GetFraction() == 0.5, "Fractional part should work");
            static_assert(b.GetFraction() == -0.25, "Fractional part of negative should work");
        }

        // Mixed arithmetic tests
        static constexpr void TestMixedArithmetic()
        {
            constexpr Fxp a(5);

            // Fxp + int
            static_assert(a + 3 == 8, "Addition with int should work");

            // int + Fxp
            static_assert(3 + a == 8, "Addition with int (reversed) should work");

            // Fxp - int
            static_assert(a - 3 == 2, "Subtraction with int should work");

            // int - Fxp
            static_assert(8 - a == 3, "Subtraction with int (reversed) should work");

            // Fxp * int
            static_assert(a * 3 == 15, "Multiplication with int should work");

            // int * Fxp
            static_assert(3 * a == 15, "Multiplication with int (reversed) should work");

            // Fxp / int
            static_assert(a / 2 == 2.5, "Division with int should work");

            // int / Fxp
            static_assert(15 / a == 3, "Division with int (reversed) should work");
        }

        // Edge case tests
        static constexpr void TestEdgeCases()
        {
            // Zero division handling - runtime only
            // Note: Division by zero cannot be tested at compile-time

            // Overflow handling - runtime only
            // Note: Overflow behavior cannot be tested at compile-time
        }

        /**
         * @brief Tests for square root operations
         *
         * Verifies that:
         * - Square root works correctly for perfect squares
         * - Square root works reasonably for non-perfect squares
         * - Square root handles edge cases (zero, small values, large values)
         */
        static constexpr void TestSqrt()
        {
            // Test with perfect square
            constexpr Fxp a(16);
            constexpr auto sqrtA = a.Sqrt();
            static_assert(sqrtA == 4, "Square root should be exact for perfect squares");

            // Test with non-perfect square
            constexpr Fxp b(10);
            constexpr auto sqrtB = b.Sqrt();
            static_assert(sqrtB > 3.1 && sqrtB < 3.3,
                "Square root should be reasonably accurate for non-perfect squares");

            // Test with small values
            constexpr Fxp small(0.01);
            constexpr auto sqrtSmall = small.Sqrt();
            static_assert(sqrtSmall > 0.08 && sqrtSmall < 0.12,
                "Square root should work with small values");

            // Test with larger values
            constexpr Fxp large(100);
            constexpr auto sqrtLarge = large.Sqrt();
            static_assert(sqrtLarge > 9.5 && sqrtLarge < 10.5,
                "Square root should be reasonably accurate for larger values");

            // Test with fractional perfect square
            constexpr Fxp fractionalPerfect(0.25); // 0.5^2
            constexpr auto sqrtFrac = fractionalPerfect.Sqrt();
            static_assert(sqrtFrac > 0.48 && sqrtFrac < 0.52,
                "Square root should be reasonably accurate for fractional perfect squares");

            // Test with edge values - small number
            constexpr Fxp verySmall(0.04); // 0.2^2
            constexpr auto sqrtVerySmall = verySmall.Sqrt();
            static_assert(sqrtVerySmall > 0.19 && sqrtVerySmall < 0.21,
                "Square root should handle small values");

            // Test with zero
            constexpr Fxp zero(0);
            constexpr auto sqrtZero = zero.Sqrt();
            static_assert(sqrtZero == 0, "Square root of zero should be zero");
        }

        /**
         * @brief Tests for small value handling
         *
         * Verifies that:
         * - Small values are handled correctly
         * - Minimum representable difference is respected
         */
        static constexpr void TestSmallValues()
        {
            // Smallest representable value (1/65536)
            constexpr Fxp smallest = Fxp::BuildRaw(1);
            static_assert(smallest > 0, "Smallest value should be positive");
            static_assert(smallest + smallest > smallest, "Smallest value addition should work");

            // Value smaller than smallest representable value should be zero
            constexpr auto tooSmall = smallest / 2;
            static_assert(tooSmall == 0, "Value smaller than minimum precision should round to zero");

            // One plus smallest value
            constexpr Fxp one(1);
            constexpr Fxp oneAndSmallest = one + smallest;
            static_assert(oneAndSmallest > one, "One plus smallest should be greater than one");
            static_assert(oneAndSmallest - one == smallest, "Difference should be exactly the smallest value");
        }

        /**
         * @brief Tests for rounding behavior consistency
         *
         * Verifies that:
         * - All rounding functions (Floor, Ceil, Round) behave consistently
         * - Edge cases are handled correctly
         * - Rounding of negative values follows expected mathematical rules
         */
        static constexpr void TestRoundingConsistency()
        {
            // Test positive values with fraction
            constexpr Fxp a(5.25);
            static_assert(a.Floor() == 5, "Floor of positive value");
            static_assert(a.Ceil() == 6, "Ceil of positive value");
            static_assert(a.Round() == 5, "Round of positive value");

            // Test negative values with fraction
            constexpr Fxp b(-3.25);
            static_assert(b.Floor() == -4, "Floor of negative value");
            static_assert(b.Ceil() == -3, "Ceil of negative value");
            static_assert(b.Round() == -3, "Round of negative value");
            static_assert(Fxp(-2.7).Round() == -3, "Round of negative value above a half");
            static_assert(Fxp::BuildRaw(-0x7FFFFFFF).Round() == Fxp::MinValue(), "Round next to MinValue");

            // Test exact positive integers
            constexpr Fxp c(7.0);
            // For exact integers, Floor and Ceil should return the same value
            static_assert(c.Floor() == 7, "Floor of positive integer value");
            // When there's no fractional part, Ceil returns the same value
            static_assert(c.Ceil() == 7, "Ceil of positive integer value");
            static_assert(c.Round() == 7, "Round of positive integer value");

            // Test exact negative integers
            constexpr Fxp d(-7.0);
            // For negative integers, Floor should return the same value
            static_assert(d.Floor() == -7, "Floor of negative integer value");
            static_assert(d.Ceil() == -7, "Ceil of negative integer value");
            static_assert(d.Round() == -7, "Round of negative integer value");

            // Test values just above integers
            constexpr Fxp justAbove(7.01);
            static_assert(justAbove.Floor() == 7, "Floor of value just above integer");
            static_assert(justAbove.Ceil() == 8, "Ceil of value just above integer");

            // Test values just below integers
            constexpr Fxp justBelow(6.99);
            static_assert(justBelow.Floor() == 6, "Floor of value just below integer");
            static_assert(justBelow.Ceil() == 7, "Ceil of value just below integer");

            // Test halfway cases
            constexpr Fxp e(4.5);
            constexpr Fxp f(-4.5);
            static_assert(e.Round() == 5, "Round of positive 0.5 should round away from zero");
            static_assert(f.Round() == -5, "Round of negative 0.5 should round away from zero");

            // Test fractional part extraction
            static_assert(a.GetFraction() > 0.24 && a.GetFraction() < 0.26, "Fractional part of positive value");
            static_assert(b.GetFraction() < -0.24 && b.GetFraction() > -0.26, "Fractional part of negative value");
        }

        /**
         * @brief Tests for boundary value analysis
         *
         * Verifies that:
         * - Values at the boundaries of the fixed-point range behave correctly
         * - Basic operations with boundary values produce expected results
         */
        static constexpr void TestBoundaryValues()
        {
            // Maximum and minimum values
            constexpr Fxp max = Fxp::MaxValue();
            constexpr Fxp min = Fxp::MinValue();
            constexpr Fxp zero;

            // Test comparison of max and min values
            static_assert(max > 0, "Max value should be positive");
            static_assert(min < 0, "Min value should be negative");
            static_assert(max > min, "Max value should be greater than min value");

            // Test operations with zero at boundaries
            constexpr Fxp maxTimesZero = max * 0;
            constexpr Fxp minTimesZero = min * 0;
            constexpr Fxp zeroTimesMax = 0 * max;
            constexpr Fxp zeroTimesMin = 0 * min;

            static_assert(maxTimesZero == 0, "Max value multiplied by zero should be zero");
            static_assert(minTimesZero == 0, "Min value multiplied by zero should be zero");
            static_assert(zeroTimesMax == 0, "Zero multiplied by max should be zero");
            static_assert(zeroTimesMin == 0, "Zero multiplied by min should be zero");

            // Test one plus zero and one minus zero
            constexpr Fxp one(1);
            constexpr Fxp onePlusZero = one + zero;
            constexpr Fxp oneMinusZero = one - zero;

            static_assert(onePlusZero == one, "One plus zero should equal one");
            static_assert(oneMinusZero == one, "One minus zero should equal one");

            // Test zero plus max and zero minus min
            constexpr Fxp zeroPlusMax = zero + max;
            constexpr Fxp zeroMinusMin = zero - min;

            static_assert(zeroPlusMax == max, "Zero plus max should equal max");
            static_assert(zeroMinusMin > 0, "Zero minus min should be positive");
        }

        // Clamp function tests
        static constexpr void TestClamp()
        {
            constexpr Fxp min = 10;
            constexpr Fxp max = 20;

            // Value within range
            constexpr Fxp inRange = Fxp::Clamp(15, min, max);
            static_assert(inRange == 15, "Clamp should return value when within range");

            // Value below min
            constexpr Fxp belowMin = Fxp::Clamp(5, min, max);
            static_assert(belowMin == min, "Clamp should return min when value < min");

            // Value above max
            constexpr Fxp aboveMax = Fxp::Clamp(25, min, max);
            static_assert(aboveMax == max, "Clamp should return max when value > max");

            // Value equals min
            constexpr Fxp atMin = Fxp::Clamp(min, min, max);
            static_assert(atMin == min, "Clamp should return min when value == min");

            // Value equals max
            constexpr Fxp atMax = Fxp::Clamp(max, min, max);
            static_assert(atMax == max, "Clamp should return max when value == max");
        }

        // Smooth step Fxp tests
        static constexpr void TestSmoothstep()
        {
            constexpr Fxp start = 10;
            constexpr Fxp end = 20;

            // t = 0 should return start
            constexpr Fxp smooth0 = Fxp::Smoothstep(start, end, 0);
            static_assert(smooth0 == start, "Smoothstep with t=0 should return start");

            // t = 1 should return end
            constexpr Fxp smooth1 = Fxp::Smoothstep(start, end, 1);
            static_assert(smooth1 == end, "Smoothstep with t=1 should return end");

            // t = 0.5 should return midpoint with smooth curve
            constexpr Fxp smooth05 = Fxp::Smoothstep(start, end, 0.5);
            static_assert(smooth05 == 15, "Smoothstep with t=0.5 should return midpoint");

            // t = 0.25 should return a value that's smoothly interpolated
            constexpr Fxp smooth025 = Fxp::Smoothstep(start, end, 0.25);

            // Smoothstep formula: 3t² - 2t³
            // At t=0.25: 3(0.25)² - 2(0.25)³ = 3(0.0625) - 2(0.015625) = 0.1875 - 0.03125 = 0.15625
            // So expected value is 10 + 0.15625 * (20 - 10) = 10 + 0.15625 * 10 = 10 + 1.5625 = 11.5625
            static_assert(smooth025 > 11.5 && smooth025 < 11.6,
                "Smoothstep with t=0.25 should return smoothly interpolated value");

            // t = 0.75 should return a value that's smoothly interpolated
            constexpr Fxp smooth075 = Fxp::Smoothstep(start, end, 0.75);

            // Smoothstep formula: 3t² - 2t³
            // At t=0.75: 3(0.75)² - 2(0.75)³ = 3(0.5625) - 2(0.421875) = 1.6875 - 0.84375 = 0.84375
            // So expected value is 10 + 0.84375 * (20 - 10) = 10 + 0.84375 * 10 = 10 + 8.4375 = 18.4375
            static_assert(smooth075 > 18.4 && smooth075 < 18.5,
                "Smoothstep with t=0.75 should return smoothly interpolated value");
        }

        // Smootherstep Fxp tests
        static constexpr void TestSmootherstep()
        {
            constexpr Fxp start = 10;
            constexpr Fxp end = 20;

            // t = 0 should return start
            constexpr Fxp smoother0 = Fxp::Smootherstep(start, end, 0);
            static_assert(smoother0 == start, "Smootherstep with t=0 should return start");

            // t = 1 should return end
            constexpr Fxp smoother1 = Fxp::Smootherstep(start, end, 1);
            static_assert(smoother1 == end, "Smootherstep with t=1 should return end");

            // t = 0.5 should return midpoint with smooth curve
            constexpr Fxp smoother05 = Fxp::Smootherstep(start, end, 0.5);
            static_assert(smoother05 == 15, "Smootherstep with t=0.5 should return midpoint");

            // t = 0.25 should return a value that's more smoothly interpolated than smoothstep
            constexpr Fxp smoother025 = Fxp::Smootherstep(start, end, 0.25);
            constexpr Fxp smooth025 = Fxp::Smoothstep(start, end, 0.25);

            // Smootherstep formula: 6t⁵ - 15t⁴ + 10t³
            // At t=0.25: 6(0.25)⁵ - 15(0.25)⁴ + 10(0.25)³ ≈ 0.1035
            // So expected value is 10 + 0.1035 * (20 - 10) ≈ 11.035
            static_assert(smoother025 > 11.0 && smoother025 < 11.1,
                "Smootherstep with t=0.25 should return smoothly interpolated value");

            // Smootherstep should be smoother than smoothstep at t=0.25
            static_assert(smoother025 < smooth025,
                "Smootherstep at t=0.25 should be less than smoothstep (starts slower)");

            // Test at t=0.75 for another reference point
            constexpr Fxp smoother075 = Fxp::Smootherstep(start, end, 0.75);
            constexpr Fxp smooth075 = Fxp::Smoothstep(start, end, 0.75);

            // Smootherstep should be smoother than smoothstep at t=0.75
            static_assert(smoother075 > smooth075,
                "Smootherstep at t=0.75 should be greater than smoothstep (ends slower)");
        }

        // Bezier curve Fxp tests
        static constexpr void TestBezier()
        {
            // Linear bezier (straight line)
            {
                constexpr Fxp p0 = 10;
                constexpr Fxp p1 = 20; // Not used in linear case
                constexpr Fxp p2 = 30; // Not used in linear case
                constexpr Fxp p3 = 40;

                // t = 0 should return first point
                constexpr Fxp bezier0 = Fxp::CubicBezier(p0, p1, p2, p3, 0);
                static_assert(bezier0 == p0, "Bezier with t=0 should return first control point");

                // t = 1 should return last point
                constexpr Fxp bezier1 = Fxp::CubicBezier(p0, p1, p2, p3, 1);
                static_assert(bezier1 == p3, "Bezier with t=1 should return last control point");

                // t = 0.5 should return midpoint for linear bezier
                constexpr Fxp bezier05 = Fxp::CubicBezier(p0, p1, p2, p3, 0.5);
                constexpr Fxp expectedMid = (p0 + p3) / 2;
                static_assert(bezier05 == expectedMid, "Linear bezier with t=0.5 should return midpoint");
            }

            // Quadratic bezier (using p1 = p2)
            {
                constexpr Fxp p0 = 0;
                constexpr Fxp p1 = 20; // Control point
                constexpr Fxp p2 = p1;  // Same as p1 to make it quadratic
                constexpr Fxp p3 = 40;

                // t = 0.5 should be at the peak of the quadratic curve
                constexpr Fxp bezier05 = Fxp::CubicBezier(p0, p1, p2, p3, 0.5);

                // For a quadratic bezier with p0=0, p1=20, p3=40, the midpoint should be at 20
                // Formula: (1-t)²·p0 + 2·(1-t)·t·p1 + t²·p3
                // At t=0.5: 0.25·0 + 2·0.25·20 + 0.25·40 = 0 + 10 + 10 = 20
                static_assert(bezier05 == 20, "Quadratic bezier with t=0.5 should return expected value");
            }

            // Cubic bezier with control points creating an S-curve
            {
                constexpr Fxp p0 = 0;
                constexpr Fxp p1 = 30;  // First control point pulls up
                constexpr Fxp p2 = 10;  // Second control point pulls down
                constexpr Fxp p3 = 40;

                // Test at t=0.25
                constexpr Fxp bezier025 = Fxp::CubicBezier(p0, p1, p2, p3, 0.25);
                // Expected value calculation for t=0.25:
                // (1-0.25)³·0 + 3·(1-0.25)²·0.25·30 + 3·(1-0.25)·0.25²·10 + 0.25³·40
                // = 0 + 3·0.5625·0.25·30 + 3·0.75·0.0625·10 + 0.015625·40
                // = 0 + 12.65625 + 1.40625 + 0.625 = ~14.6875
                static_assert(bezier025 > 14.6 && bezier025 < 14.7,
                    "Cubic bezier with t=0.25 should return expected value");

                // Test at t=0.75
                constexpr Fxp bezier075 = Fxp::CubicBezier(p0, p1, p2, p3, 0.75);
                // Expected value calculation for t=0.75:
                // (1-0.75)³·0 + 3·(1-0.75)²·0.75·30 + 3·(1-0.75)·0.75²·10 + 0.75³·40
                // = 0 + 3·0.0625·0.75·30 + 3·0.25·0.5625·10 + 0.421875·40
                // = 0 + 4.21875 + 4.21875 + 16.875 = ~25.3125
                static_assert(bezier075 > 25.2 && bezier075 < 25.4,
                    "Cubic bezier with t=0.75 should return expected value");
            }

            // Test extrapolation (t < 0 or t > 1)
            {
                constexpr Fxp p0 = 0;
                constexpr Fxp p1 = 10;
                constexpr Fxp p2 = 30;
                constexpr Fxp p3 = 40;

                // t = -0.5 (extrapolate before start)
                constexpr Fxp bezierNeg = Fxp::CubicBezier(p0, p1, p2, p3, -0.5);
                // Should be less than p0 since control point p1 is above p0
                static_assert(bezierNeg < p0, "Bezier with t=-0.5 should extrapolate before start");

                // t = 1.5 (extrapolate after end)
                constexpr Fxp bezierOver = Fxp::CubicBezier(p0, p1, p2, p3, 1.5);
                // Should be greater than p3 since control point p2 is below p3
                static_assert(bezierOver > p3, "Bezier with t=1.5 should extrapolate after end");
            }
        }

        // EaseIn Fxp tests
        static constexpr void TestEaseIn()
        {
            constexpr Fxp start = 10;
            constexpr Fxp end = 20;

            // t = 0 should return start
            constexpr Fxp ease0 = Fxp::EaseIn(start, end, 0);
            static_assert(ease0 == start, "EaseIn with t=0 should return start value");

            // t = 1 should return end
            constexpr Fxp ease1 = Fxp::EaseIn(start, end, 1);
            static_assert(ease1 == end, "EaseIn with t=1 should return end value");

            // t = 0.5 should return a value closer to start than linear
            constexpr Fxp ease05 = Fxp::EaseIn(start, end, 0.5);
            constexpr Fxp linear05 = Fxp::Lerp(start, end, 0.5);
            static_assert(ease05 < linear05, "EaseIn at t=0.5 should be less than linear");
            static_assert(ease05 > start, "EaseIn at t=0.5 should be greater than start");
        }

        // EaseOut Fxp tests
        static constexpr void TestEaseOut()
        {
            constexpr Fxp start = 10;
            constexpr Fxp end = 20;

            // t = 0 should return start
            constexpr Fxp ease0 = Fxp::EaseOut(start, end, 0);
            static_assert(ease0 == start, "EaseOut with t=0 should return start value");

            // t = 1 should return end
            constexpr Fxp ease1 = Fxp::EaseOut(start, end, 1);
            static_assert(ease1 == end, "EaseOut with t=1 should return end value");

            // t = 0.5 should return a value closer to end than linear
            constexpr Fxp ease05 = Fxp::EaseOut(start, end, 0.5);
            constexpr Fxp linear05 = Fxp::Lerp(start, end, 0.5);
            static_assert(ease05 > linear05, "EaseOut at t=0.5 should be greater than linear");
            static_assert(ease05 < end, "EaseOut at t=0.5 should be less than end");
        }

        // CubicEaseIn Fxp tests
        static constexpr void TestCubicEaseIn()
        {
            constexpr Fxp start = 10;
            constexpr Fxp end = 20;

            // t = 0 should return start
            constexpr Fxp ease0 = Fxp::CubicEaseIn(start, end, 0);
            static_assert(ease0 == start, "CubicEaseIn with t=0 should return start value");

            // t = 1 should return end
            constexpr Fxp ease1 = Fxp::CubicEaseIn(start, end, 1);
            static_assert(ease1 == end, "CubicEaseIn with t=1 should return end value");

            // t = 0.5 should be more pronounced than quadratic EaseIn
            constexpr Fxp cubicEase05 = Fxp::CubicEaseIn(start, end, 0.5);
            constexpr Fxp quadEase05 = Fxp::EaseIn(start, end, 0.5);
            static_assert(cubicEase05 < quadEase05, "CubicEaseIn at t=0.5 should be less than quadratic EaseIn");
        }

        // CubicEaseOut Fxp tests
        static constexpr void TestCubicEaseOut()
        {
            constexpr Fxp start = 10;
            constexpr Fxp end = 20;

            // t = 0 should return start
            constexpr Fxp ease0 = Fxp::CubicEaseOut(start, end, 0);
            static_assert(ease0 == start, "CubicEaseOut with t=0 should return start value");

            // t = 1 should return end
            constexpr Fxp ease1 = Fxp::CubicEaseOut(start, end, 1);
            static_assert(ease1 == end, "CubicEaseOut with t=1 should return end value");

            // t = 0.5 should be more pronounced than quadratic EaseOut
            constexpr Fxp cubicEase05 = Fxp::CubicEaseOut(start, end, 0.5);
            constexpr Fxp quadEase05 = Fxp::EaseOut(start, end, 0.5);
            static_assert(cubicEase05 > quadEase05, "CubicEaseOut at t=0.5 should be greater than quadratic EaseOut");
        }

        // ElasticEaseIn Fxp tests
        static constexpr void TestElasticEaseIn()
        {
            constexpr Fxp start = 10;
            constexpr Fxp end = 20;

            // t = 0 should return start
            constexpr Fxp ease0 = Fxp::ElasticEaseIn(start, end, 0);
            static_assert(ease0 == start, "ElasticEaseIn with t=0 should return start value");

            // t = 1 should return end
            constexpr Fxp ease1 = Fxp::ElasticEaseIn(start, end, 1);
            static_assert(ease1 == end, "ElasticEaseIn with t=1 should return end value");

            // t = 0.5 should overshoot the range
            constexpr Fxp ease05 = Fxp::ElasticEaseIn(start, end, 0.5);
            static_assert(ease05 > end, "ElasticEaseIn at t=0.5 should overshoot above end value");
        }

        // BounceEaseIn Fxp tests
        static constexpr void TestBounceEaseIn()
        {
            constexpr Fxp start = 10;
            constexpr Fxp end = 20;

            // t = 0 should return start
            constexpr Fxp ease0 = Fxp::BounceEaseIn(start, end, 0);
            static_assert(ease0 == start, "BounceEaseIn with t=0 should return start value");

            // t = 1 should return end
            constexpr Fxp ease1 = Fxp::BounceEaseIn(start, end, 1);
            static_assert(ease1 == end, "BounceEaseIn with t=1 should return end value");

            // t = 0.5 should be below the linear Fxp
            constexpr Fxp ease05 = Fxp::BounceEaseIn(start, end, 0.5);
            constexpr Fxp linear05 = Fxp::Lerp(start, end, 0.5);
            static_assert(ease05 < linear05, "BounceEaseIn at t=0.5 should be below linear Fxp");
        }

        // BounceEaseOut Fxp tests
        static constexpr void TestBounceEaseOut()
        {
            constexpr Fxp start = 10;
            constexpr Fxp end = 20;

            // t = 0 should return start
            constexpr Fxp ease0 = Fxp::BounceEaseOut(start, end, 0);
            static_assert(ease0 == start, "BounceEaseOut with t=0 should return start value");

            // t = 1 should return end
            constexpr Fxp ease1 = Fxp::BounceEaseOut(start, end, 1);
            static_assert(ease1 == end, "BounceEaseOut with t=1 should return end value");

            // t = 0.5 should be above the linear Fxp
            constexpr Fxp ease05 = Fxp::BounceEaseOut(start, end, 0.5);
            constexpr Fxp linear05 = Fxp::Lerp(start, end, 0.5);
            static_assert(ease05 > linear05, "BounceEaseOut at t=0.5 should be above linear Fxp");
        }

        // Aliases tests
        static constexpr void TestAliases()
        {
            // Test Fxp as FixedPoint<16, 16>
            constexpr FixedPoint<16, 16> fxp(10);
            static_assert(fxp.RawValue() == (10 << 16), "Fxp alias should work");

            // Test HFxp as FixedPoint<24, 8>
            constexpr FixedPoint<24, 8> hfxp(10);
            static_assert(hfxp.RawValue() == (10 << 8), "HFxp alias should work");
        }

        /**
         * @brief Run all tests in the test suite
         *
         * This function executes all the test functions in the FxpTests struct.
         * If any test fails, the static_assert will fail at compile time.
         */
        // ============================================
        // Multi-format tests (Q8.24 / Q24.8)
        // ============================================

        // ---- FixedPoint Q8.24 arithmetic ----
        static constexpr void TestFxp_Q8_24()
        {
            using F = Fxp8_24;

            constexpr F a(2.5);
            constexpr F b(1.25);

            static_assert(a + b == F(3.75), "Fxp8_24 addition");
            static_assert(a - b == F(1.25), "Fxp8_24 subtraction");
            static_assert(a * b == F(3.125), "Fxp8_24 multiplication");
            static_assert(a / b == F(2.0), "Fxp8_24 division");

            constexpr F neg = -a;
            static_assert(neg == F(-2.5), "Fxp8_24 negation");

            constexpr F sqrtVal(4.0);
            constexpr F sqrtResult = sqrtVal.Sqrt();
            static_assert(sqrtResult > F(1.9) && sqrtResult < F(2.1), "Fxp8_24 Sqrt(4) ~2");

            constexpr F zero(0.0);
            static_assert(zero.Sqrt() == zero, "Fxp8_24 Sqrt(0) = 0");
        }

        // ---- FixedPoint Q24.8 arithmetic ----
        static constexpr void TestFxp_Q24_8()
        {
            using F = Fxp24_8;

            constexpr F a(100.5);
            constexpr F b(2.0);

            static_assert(a + b == F(102.5), "Fxp24_8 addition");
            static_assert(a - b == F(98.5), "Fxp24_8 subtraction");
            static_assert(a * b == F(201.0), "Fxp24_8 multiplication");
            static_assert(a / b == F(50.25), "Fxp24_8 division");

            constexpr F neg = -a;
            static_assert(neg == F(-100.5), "Fxp24_8 negation");

            constexpr F sqrtVal(100.0);
            constexpr F sqrtResult = sqrtVal.Sqrt();
            static_assert(sqrtResult > F(9.5) && sqrtResult < F(10.5), "Fxp24_8 Sqrt(100) ~10");
        }

        // ---- FixedPoint Q8.24 edge cases ----
        static constexpr void TestFxp_Q8_24_EdgeCases()
        {
            using F = Fxp8_24;

            // Min/Max values
            static_assert(F::MinValue() < F(0), "Fxp8_24 MinValue is negative");
            static_assert(F::MaxValue() > F(0), "Fxp8_24 MaxValue is positive");
            static_assert(F::MinValue() < F::MaxValue(), "Fxp8_24 Min < Max");

            // Epsilon is the smallest representable positive value
            constexpr F eps = F::Epsilon();
            static_assert(eps > F(0), "Fxp8_24 Epsilon > 0");
            static_assert(eps < F(0.001), "Fxp8_24 Epsilon is tiny");

            // NearOne is just below 1.0
            constexpr F nearOne = F::NearOne();
            static_assert(nearOne < F(1), "Fxp8_24 NearOne < 1");
            static_assert(nearOne > F(0.99), "Fxp8_24 NearOne close to 1");

            // Zero and One constants
            static_assert(F::Zero() == F(0), "Fxp8_24 Zero");
            static_assert(F::One() == F(1), "Fxp8_24 One");

            // Sqrt of negative returns zero (guard)
            constexpr F negVal(-4.0);
            static_assert(negVal.Sqrt() == F::Zero(), "Fxp8_24 Sqrt(negative) = 0");

            // Sqrt of MaxValue doesn't crash (result is positive)
            constexpr F sqrtMax = F::MaxValue().Sqrt();
            static_assert(sqrtMax > F(0), "Fxp8_24 Sqrt(MaxValue) > 0");

            // Division by a small but safe value
            constexpr F smallDiv = F(1) / F(0.01);
            static_assert(smallDiv > F(90) && smallDiv < F(110), "Fxp8_24 1/0.01 ~100");
        }

        // ---- FixedPoint Q24.8 edge cases ----
        static constexpr void TestFxp_Q24_8_EdgeCases()
        {
            using F = Fxp24_8;

            static_assert(F::MinValue() < F(0), "Fxp24_8 MinValue is negative");
            static_assert(F::MaxValue() > F(0), "Fxp24_8 MaxValue is positive");
            static_assert(F::MinValue() < F::MaxValue(), "Fxp24_8 Min < Max");

            constexpr F eps = F::Epsilon();
            static_assert(eps > F(0), "Fxp24_8 Epsilon > 0");
            static_assert(eps < F(0.01), "Fxp24_8 Epsilon is tiny");

            constexpr F nearOne = F::NearOne();
            static_assert(nearOne < F(1), "Fxp24_8 NearOne < 1");
            static_assert(nearOne > F(0.9), "Fxp24_8 NearOne close to 1");

            // Sqrt of negative returns zero
            constexpr F negVal(-100.0);
            static_assert(negVal.Sqrt() == F::Zero(), "Fxp24_8 Sqrt(negative) = 0");

            // Sqrt of MaxValue is positive
            constexpr F sqrtMax = F::MaxValue().Sqrt();
            static_assert(sqrtMax > F(0), "Fxp24_8 Sqrt(MaxValue) > 0");

            // Q24.8 has large integer range but low fractional precision
            // Verify a large integer value works
            constexpr F largeInt(8000.0);
            static_assert(largeInt + F(1) == F(8001), "Fxp24_8 large integer arithmetic");

            // Q24.8 has 8 fractional bits = 1/256 precision
            // 1/3 should round to ~85/256 ≈ 0.332
            constexpr F third = F(1) / F(3);
            static_assert(third > F(0.32) && third < F(0.34), "Fxp24_8 1/3 within precision");
        }

        // ---- Cross-format Convert / ConvertUnchecked ----
        static constexpr void TestCrossFormatConvert()
        {
            // Safe Convert: Q24.8 -> Q16.16 (more frac bits, fewer int bits - safe)
            constexpr Fxp24_8 src24_8(3.5);
            constexpr Fxp safeResult = Fxp::Convert(src24_8);
            static_assert(safeResult == Fxp(3.5), "Convert Q24.8->Q16.16 safe");

            // Safe Convert: Q8.24 -> Q16.16 (more frac bits, fewer int bits - safe)
            constexpr Fxp8_24 src8_24(2.25);
            constexpr Fxp safeResult2 = Fxp::Convert(src8_24);
            static_assert(safeResult2 == Fxp(2.25), "Convert Q8.24->Q16.16 safe");

            // ConvertUnchecked: Q16.16 -> Q24.8 (loses fractional precision)
            constexpr Fxp src16_16(5.25);
            constexpr Fxp24_8 uncheckedResult = Fxp24_8::ConvertUnchecked(src16_16);
            // 5.25 in Q24.8 = 5.25 * 256 = 1344; in Q16.16 = 5.25 * 65536 = 344064
            // Convert: 344064 >> 8 = 1344, so 1344/256 = 5.25 (exact in this case)
            static_assert(uncheckedResult == Fxp24_8(5.25), "ConvertUnchecked Q16.16->Q24.8");

            // ConvertUnchecked: Q16.16 -> Q8.24 (loses integer range)
            constexpr Fxp smallVal(3.5);
            constexpr Fxp8_24 uncheckedResult2 = Fxp8_24::ConvertUnchecked(smallVal);
            static_assert(uncheckedResult2 == Fxp8_24(3.5), "ConvertUnchecked Q16.16->Q8.24");

            // ConvertUnchecked with value that loses precision: Q16.16 1/3 -> Q24.8
            constexpr Fxp oneThird = Fxp(1) / Fxp(3);
            constexpr Fxp24_8 oneThird_24_8 = Fxp24_8::ConvertUnchecked(oneThird);
            // Q16.16 1/3 ≈ 21845, >> 8 = 85, 85/256 ≈ 0.332
            static_assert(oneThird_24_8 > Fxp24_8(0.32) && oneThird_24_8 < Fxp24_8(0.34),
                "ConvertUnchecked Q16.16 1/3 -> Q24.8 loses precision but is close");
        }

        static constexpr void RunAll()
        {
            TestConstruction();
            TestConversion();
            TestArithmetic();
            TestMultiplication();
            TestDivision();
            TestMixedOperations();
            TestComprehensiveFormats();
            TestComparisons();
            TestAliases();
            TestBitOperations();
            TestTypeConversion();
            TestAdvancedArithmetic();
            TestMixedArithmetic();
            TestEdgeCases();
            TestSqrt();
            TestSmallValues();
            TestRoundingConsistency();
            TestBoundaryValues();
            TestClamp();
            TestSmoothstep();
            TestSmootherstep();
            TestBezier();
            TestEaseIn();
            TestEaseOut();
            TestCubicEaseIn();
            TestCubicEaseOut();
            TestElasticEaseIn();
            TestBounceEaseIn();
            TestBounceEaseOut();
            TestFxp_Q8_24();
            TestFxp_Q24_8();
            TestFxp_Q8_24_EdgeCases();
            TestFxp_Q24_8_EdgeCases();
            TestCrossFormatConvert();
        }
    };

    // Execute all tests at compile time
    static_assert((FxpTests::RunAll(), true), "Fxp tests failed");
}
