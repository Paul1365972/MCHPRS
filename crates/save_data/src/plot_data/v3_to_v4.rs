use super::v4_to_v5::{ChunkDataV4, PlotDataV4};
use super::{PlotData, SavedTick, Tps, WorldSendRate};
use mchprs_blocks::BlockPos;
use mchprs_redstone::tick_queue::TickPriority;
use rustc_hash::FxHashMap;
use serde::Deserialize;

#[derive(Debug, Deserialize)]
pub struct TickEntryV3 {
    ticks_left: u32,
    tick_priority: TickPriority,
    pos: BlockPos,
}

#[derive(Debug, Deserialize)]
pub struct PlotDataV3 {
    pub tps: Tps,
    pub world_send_rate: WorldSendRate,
    pub chunk_data: Vec<ChunkDataV4>,
    pub pending_ticks: Vec<TickEntryV3>,
}

impl PlotDataV3 {
    pub fn upgrade(self) -> PlotDataV4 {
        let plot_width = super::chunk_width(self.chunk_data.len());
        let mut sections = FxHashMap::default();
        let pending_ticks = self
            .pending_ticks
            .into_iter()
            .filter_map(|tick| {
                let local_chunk_x = (tick.pos.x >> 4).checked_rem_euclid(plot_width)?;
                let local_chunk_z = (tick.pos.z >> 4).checked_rem_euclid(plot_width)?;
                let chunk_idx = PlotData::chunk_idx(plot_width, local_chunk_x, local_chunk_z);
                let section_y = (tick.pos.y >> 4) as usize;
                let section = self.chunk_data[chunk_idx].sections.get(section_y);
                let block_id = match section.and_then(Option::as_ref) {
                    Some(section) => sections
                        .entry((chunk_idx, section_y))
                        .or_insert_with(|| section.clone().load())
                        .get_block(
                            (tick.pos.x & 0xF) as u32,
                            (tick.pos.y & 0xF) as u32,
                            (tick.pos.z & 0xF) as u32,
                        ),
                    None => 0,
                };
                Some(SavedTick {
                    ticks_left: tick.ticks_left,
                    priority: tick.tick_priority,
                    pos: tick.pos,
                    block_id,
                })
            })
            .collect();
        PlotDataV4 {
            tps: self.tps,
            world_send_rate: self.world_send_rate,
            chunk_data: self.chunk_data,
            pending_ticks,
        }
    }
}
