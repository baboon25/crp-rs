use std::slice::SliceIndex;

use crate::{Count, INVALID_ID, Index, VertexIdPair, Weight};

pub struct Dijkstra {
    dist: Vec<Weight>,
    round: Vec<Count>,
    parent: Vec<VertexIdPair>,
    cur_round: Count,
}

pub struct IDKeyPair {
    pub id: u32,
    pub key: Weight,
}

pub struct IDKeyTriple {
    pub id: u32,
    pub vertex_id: Index,
    pub key: Weight,
}

pub trait IDType: SliceIndex<[u32], Output = u32> + Copy {}

impl<U: SliceIndex<[u32], Output = u32> + Copy> IDType for U {}

#[derive(Debug, Default)]
pub struct MinIDQueue<T: IDType> {
    /// Position of each id in `heap`, or `INVALID_ID` if the id is not queued.
    id_pos: Vec<u32>,
    /// 4-ary min-heap of (id, key) entries, ordered by key.
    heap: Vec<(T, Weight)>,
}

impl<T: IDType> MinIDQueue<T> {
    const TREE_ARITY: usize = 4;

    pub fn new(id_count: usize) -> Self {
        Self {
            id_pos: vec![INVALID_ID; id_count],
            heap: Vec::with_capacity(id_count),
        }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.heap.is_empty()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.heap.len()
    }

    #[inline]
    pub fn id_count(&self) -> usize {
        self.id_pos.len()
    }

    #[inline]
    pub fn contains_id(&self, id: T) -> bool {
        self.id_pos[id] != INVALID_ID
    }

    pub fn clear(&mut self) {
        for &(id, _) in &self.heap {
            self.id_pos[id] = INVALID_ID;
        }
        self.heap.clear();
    }

    pub fn swap(&mut self, other: &mut Self) {
        std::mem::swap(self, other);
    }

    /// Current key of `id`. Panics in debug builds if `id` is not queued.
    pub fn get_key(&self, id: T) -> Weight {
        let pos = self.id_pos[id];
        debug_assert!(pos != INVALID_ID, "id is not in the queue");
        self.heap[pos as usize].1
    }

    /// Smallest (id, key) entry, without removing it.
    pub fn peek(&self) -> Option<(T, Weight)> {
        self.heap.first().copied()
    }

    /// Smallest key, or `None` if the queue is empty.
    pub fn peek_key(&self) -> Option<Weight> {
        self.heap.first().map(|&(_, key)| key)
    }

    /// Removes and returns the smallest (id, key) entry.
    pub fn pop(&mut self) -> Option<(T, Weight)> {
        if self.heap.is_empty() {
            return None;
        }
        let top = self.heap.swap_remove(0);
        self.id_pos[top.0] = INVALID_ID;
        if let Some(&(id, _)) = self.heap.first() {
            self.id_pos[id] = 0;
            self.move_down_in_tree(0);
        }
        Some(top)
    }

    /// Inserts `id` with `key`. `id` must not be queued yet.
    pub fn push(&mut self, id: T, key: Weight) {
        debug_assert!(!self.contains_id(id), "id is already in the queue");
        let pos = self.heap.len();
        self.heap.push((id, key));
        self.id_pos[id] = pos as u32;
        self.move_up_in_tree(pos);
    }

    /// Inserts `id`, or lowers its key if it is already queued.
    pub fn push_or_decrease(&mut self, id: T, key: Weight) {
        if self.contains_id(id) {
            self.decrease_key(id, key);
        } else {
            self.push(id, key);
        }
    }

    /// Lowers the key of a queued `id` if `key` is smaller. Returns whether it changed.
    pub fn decrease_key(&mut self, id: T, key: Weight) -> bool {
        debug_assert!(self.contains_id(id), "id is not in the queue");
        let pos = self.id_pos[id] as usize;
        if self.heap[pos].1 > key {
            self.heap[pos].1 = key;
            self.move_up_in_tree(pos);
            true
        } else {
            false
        }
    }

    /// Raises the key of a queued `id` if `key` is larger. Returns whether it changed.
    pub fn increase_key(&mut self, id: T, key: Weight) -> bool {
        debug_assert!(self.contains_id(id), "id is not in the queue");
        let pos = self.id_pos[id] as usize;
        if self.heap[pos].1 < key {
            self.heap[pos].1 = key;
            self.move_down_in_tree(pos);
            true
        } else {
            false
        }
    }

    /// Swaps two heap entries and keeps `id_pos` in sync.
    #[inline]
    fn swap_entries(&mut self, a: usize, b: usize) {
        self.heap.swap(a, b);
        self.id_pos[self.heap[a].0] = a as u32;
        self.id_pos[self.heap[b].0] = b as u32;
    }

    fn move_up_in_tree(&mut self, mut pos: usize) {
        while pos != 0 {
            let parent = (pos - 1) / Self::TREE_ARITY;
            if self.heap[parent].1 <= self.heap[pos].1 {
                return;
            }
            self.swap_entries(pos, parent);
            pos = parent;
        }
    }

    fn move_down_in_tree(&mut self, mut pos: usize) {
        loop {
            let first_child = Self::TREE_ARITY * pos + 1;
            if first_child >= self.heap.len() {
                return;
            }
            let end = (first_child + Self::TREE_ARITY).min(self.heap.len());
            let mut smallest = first_child;
            for c in first_child + 1..end {
                if self.heap[smallest].1 > self.heap[c].1 {
                    smallest = c;
                }
            }
            if self.heap[smallest].1 >= self.heap[pos].1 {
                return;
            }
            self.swap_entries(pos, smallest);
            pos = smallest;
        }
    }
}
