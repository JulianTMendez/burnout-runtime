#[global_allocator]
static ALLOC: platform::alloc_count::Counting = platform::alloc_count::Counting;

fn main() -> anyhow::Result<()> {
    viewer::run()
}
