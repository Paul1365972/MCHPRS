use std::ops::RangeInclusive;

// PLLE2 DIVCLK_DIVIDE and CLKOUT0_DIVIDE ranges (UG953).
const INPUT_DIVIDERS: RangeInclusive<u32> = 1..=56;
const OUTPUT_DIVIDERS: RangeInclusive<u32> = 1..=128;

const TIMES_BITS: u32 = 12;
const FLAGS_BITS: u32 = 2;
const OUTPUT_FLAGS_SHIFT: u32 = TIMES_BITS;
const INPUT_TIMES_SHIFT: u32 = OUTPUT_FLAGS_SHIFT + FLAGS_BITS;
const INPUT_FLAGS_SHIFT: u32 = INPUT_TIMES_SHIFT + TIMES_BITS;
const PAYLOAD_BITS: u32 = INPUT_FLAGS_SHIFT + FLAGS_BITS;

#[derive(Debug, Clone)]
pub struct Pll {
    pub multiplier: u32,
    pub vco_hertz: RangeInclusive<u64>,
    pub phase_detector_hertz: RangeInclusive<u64>,
    pub global_buffer_maximum_hertz: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PllSetting {
    pub input_divider: u32,
    pub output_divider: u32,
}

impl Pll {
    pub fn fastest_setting(&self, input_hertz: u32, maximum_hertz: f64) -> Option<PllSetting> {
        let settings = INPUT_DIVIDERS.flat_map(|input_divider| {
            OUTPUT_DIVIDERS.map(move |output_divider| PllSetting {
                input_divider,
                output_divider,
            })
        });
        settings
            .filter(|&setting| self.allows(setting, input_hertz))
            .filter(|&setting| self.output_hertz(setting, input_hertz) <= maximum_hertz)
            .max_by(|&setting, &other| {
                let output = |setting| self.output_hertz(setting, input_hertz);
                output(setting)
                    .total_cmp(&output(other))
                    .then(other.input_divider.cmp(&setting.input_divider))
            })
    }

    pub fn output_hertz(&self, setting: PllSetting, input_hertz: u32) -> f64 {
        f64::from(input_hertz) * f64::from(self.multiplier)
            / f64::from(setting.input_divider * setting.output_divider)
    }

    fn allows(&self, setting: PllSetting, input_hertz: u32) -> bool {
        let input = u64::from(input_hertz);
        let input_divider = u64::from(setting.input_divider);
        let multiplied = input * u64::from(self.multiplier);
        let within = |range: &RangeInclusive<u64>, hertz: u64| {
            range.start() * input_divider <= hertz && hertz <= range.end() * input_divider
        };
        within(&self.phase_detector_hertz, input)
            && within(&self.vco_hertz, multiplied)
            && multiplied
                <= self.global_buffer_maximum_hertz
                    * input_divider
                    * u64::from(setting.output_divider)
    }
}

impl PllSetting {
    pub fn target_argument(self) -> u64 {
        let (output_times, output_flags) = counter(self.output_divider);
        let (input_times, input_flags) = counter(self.input_divider);
        u64::from(output_times)
            | u64::from(output_flags) << OUTPUT_FLAGS_SHIFT
            | u64::from(input_times) << INPUT_TIMES_SHIFT
            | u64::from(input_flags) << INPUT_FLAGS_SHIFT
    }
}

pub fn package_definitions() -> String {
    format!(
        "    localparam int PLL_PAYLOAD_BITS = {PAYLOAD_BITS};\n\
         \n    \
         typedef struct packed {{\n        \
             logic [{flags_end}:0] input_flags;\n        \
             logic [{times_end}:0] input_times;\n        \
             logic [{flags_end}:0] output_flags;\n        \
             logic [{times_end}:0] output_times;\n    \
         }} pll_payload_t;\n",
        flags_end = FLAGS_BITS - 1,
        times_end = TIMES_BITS - 1,
    )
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
