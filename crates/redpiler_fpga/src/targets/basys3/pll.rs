use std::ops::RangeInclusive;

// Basys 3 reference manual.
pub const OSCILLATOR_HERTZ: u32 = 100_000_000;
// With input dividers 3, 4 and 5, VCO runs at 1600, 1200 and 960 MHz.
const MULTIPLIER: u32 = 48;
// DS181 v1.27.1 speed grade -1: Table 38 (PLL) and Table 32 (BUFG).
const VCO_HERTZ: RangeInclusive<u64> = 800_000_000..=1_600_000_000;
const PHASE_DETECTOR_HERTZ: RangeInclusive<u64> = 19_000_000..=450_000_000;
const GLOBAL_BUFFER_MAXIMUM_HERTZ: u64 = 464_000_000;
// PLLE2 DIVCLK_DIVIDE and CLKOUT0_DIVIDE ranges (UG953).
const INPUT_DIVIDERS: RangeInclusive<u32> = 1..=56;
const OUTPUT_DIVIDERS: RangeInclusive<u32> = 1..=128;

// board_pkg.sv holds the oscillator and the multiplier too, and pll_payload_t in this layout.
const TIMES_BITS: u32 = 12;
const FLAGS_BITS: u32 = 2;
const OUTPUT_FLAGS_SHIFT: u32 = TIMES_BITS;
const INPUT_TIMES_SHIFT: u32 = OUTPUT_FLAGS_SHIFT + FLAGS_BITS;
const INPUT_FLAGS_SHIFT: u32 = INPUT_TIMES_SHIFT + TIMES_BITS;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PllSetting {
    input_divider: u32,
    output_divider: u32,
}

impl PllSetting {
    pub fn fastest(maximum_hertz: f64) -> Option<PllSetting> {
        let settings = INPUT_DIVIDERS.flat_map(|input_divider| {
            OUTPUT_DIVIDERS.map(move |output_divider| PllSetting {
                input_divider,
                output_divider,
            })
        });
        settings
            .filter(|setting| setting.is_allowed() && setting.output_hertz() <= maximum_hertz)
            .max_by(|setting, other| {
                let faster = setting.output_hertz().total_cmp(&other.output_hertz());
                faster.then(other.input_divider.cmp(&setting.input_divider))
            })
    }

    pub fn output_hertz(self) -> f64 {
        f64::from(OSCILLATOR_HERTZ) * f64::from(MULTIPLIER)
            / f64::from(self.input_divider * self.output_divider)
    }

    fn is_allowed(self) -> bool {
        let input = u64::from(OSCILLATOR_HERTZ);
        let input_divider = u64::from(self.input_divider);
        let multiplied = input * u64::from(MULTIPLIER);
        let within = |range: RangeInclusive<u64>, hertz: u64| {
            range.start() * input_divider <= hertz && hertz <= range.end() * input_divider
        };
        within(PHASE_DETECTOR_HERTZ, input)
            && within(VCO_HERTZ, multiplied)
            && multiplied
                <= GLOBAL_BUFFER_MAXIMUM_HERTZ * input_divider * u64::from(self.output_divider)
    }

    pub fn target_argument(self) -> u64 {
        let (output_times, output_flags) = counter(self.output_divider);
        let (input_times, input_flags) = counter(self.input_divider);
        u64::from(output_times)
            | u64::from(output_flags) << OUTPUT_FLAGS_SHIFT
            | u64::from(input_times) << INPUT_TIMES_SHIFT
            | u64::from(input_flags) << INPUT_FLAGS_SHIFT
    }
}

// XAPP888 v1.8 Tables 1, 2, 8: high/low counts (64 encoded as 0) plus EDGE and NO COUNT flags.
fn counter(divider: u32) -> (u16, u16) {
    let high = (divider / 2).max(1);
    let low = divider - divider / 2;
    let no_count = divider == 1;
    let edge = divider % 2 == 1 && !no_count;
    let flags = u16::from(edge) << 1 | u16::from(no_count);
    ((((high % 64) << 6) | (low % 64)) as u16, flags)
}
