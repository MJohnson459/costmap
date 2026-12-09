# Migration guide

## 0.2 to 0.3

0.3.0 is unreleased. `Cargo.toml` still says 0.2.0, and `since = "0.3.0"` on a deprecation names the coming release. Until 0.3.0 is published, pin a revision:

```toml
costmap = { git = "https://github.com/MJohnson459/costmap", rev = "<commit>" }
```

This section lists every change that breaks or deprecates 0.2 code. The [changelog](CHANGELOG.md) lists what 0.3 adds.

### `Grid2d` is now `DenseGrid`

The crate has a sparse grid, `TiledGrid`, beside the dense one, so the dense one is named for what it is. `Grid2d` remains as a deprecated alias and will be removed in 0.4. The `Costmap` and `OccupancyGrid` aliases are unchanged.

```rust
// 0.2
use costmap::Grid2d;
// 0.3
use costmap::DenseGrid;
```

The module `costmap::grid::grid2d` is now `costmap::grid::dense`.

### `DenseGrid` methods

The constructors take a `Lattice` and a `CellRegion` where they took a `MapInfo` (see [`MapInfo` is removed](#mapinfo-is-removed)). The 0.2 constructor names are removed. The other old names still compile, with a deprecation warning, and will be removed in 0.4.

| 0.2 | 0.3 |
| --- | --- |
| `Grid2d::new(info)` | `DenseGrid::new(lattice, cells)` |
| `Grid2d::new_with_value(info, value)` | `DenseGrid::filled(lattice, cells, value)` |
| `Grid2d::new_with(info, f)` | `DenseGrid::from_fn(lattice, cells, f)` |
| `Grid2d::init(info, data)` | `DenseGrid::from_vec(lattice, cells, data)` |
| `Grid2d::init_with_value(info, data, fill)` | `DenseGrid::from_vec(lattice, cells, data)?.with_fill(fill)` |
| `grid.width()` (deprecated) | `grid.size().x` |
| `grid.height()` (deprecated) | `grid.size().y` |
| `grid.iter()` (deprecated) | `grid.as_slice().iter()` |
| `grid.iter_mut()` (deprecated) | `grid.as_mut_slice().iter_mut()` |
| `grid.update_origin(origin)` (deprecated) | `grid.move_to(origin)` |
| `grid.update_center(center)` (deprecated) | `grid.center_on(center)` |
| `grid.resize_map(size, resolution, origin)` (deprecated) | `grid.reset_to(Lattice::new(origin, resolution), CellRegion::from_size(size))` |
| `grid.reset_map(lower, upper)` (deprecated) | `grid.clear_region(CellRegion::new(lower, upper))` |

`with_fill` sets the value that `clear`, `move_to`, `reset_to` and `clear_region` give to new or reset cells. `filled` uses its value as the fill value; the other constructors use `Default::default`.

### `MapInfo` is removed

A grid is its `Lattice` and the rectangle of cells it holds, a `CellRegion`. `MapInfo` repeated both, and `DenseGrid::info()` is removed with it. `CellRegion::from_size(size)` is the rectangle of `size` cells from (0, 0); `CellRegion::sized(min, size)` starts at `min`.

```rust
// 0.2
let info = MapInfo { width: 200, height: 200, resolution: 0.05, origin: Vec2::new(-5.0, -5.0) };
let map = Costmap::new_with_value(info, COST_FREE);
// 0.3
let lattice = Lattice::new(DVec2::new(-5.0, -5.0), 0.05);
let map = Costmap::filled(lattice, CellRegion::from_size(UVec2::splat(200)), COST_FREE);
```

| 0.2 | 0.3 |
| --- | --- |
| `MapInfo::square(n, resolution)` | `Lattice::new(DVec2::ZERO, resolution)`, `CellRegion::from_size(UVec2::splat(n))` |
| `grid.info().width`, `height` | `grid.size().x`, `y` |
| `grid.info().resolution` | `grid.lattice().resolution` |
| `grid.info().origin` | `grid.world_bounds().min` |
| `info.world_width()`, `world_height()` | `grid.world_bounds().max - grid.world_bounds().min` |
| `info.world_center()` | midpoint of `grid.world_bounds()` |
| `LayeredCostmap::new(info, fill, rolling)` | `LayeredCostmap::new(lattice, cells, fill, rolling)` |
| `ObstacleLayer::new(info, config)` | `ObstacleLayer::new(lattice, cells, config)` |

`world_bounds()` runs from the lower-left corner of the first cell held to the upper-right corner of the last; after `move_to` it is where the grid now lies. A window of another grid shares its lattice: `Costmap::from_vec(map.lattice(), CellRegion::sized(min, size), data)`.

### World coordinates are `f64`

Positions in the world frame, map resolution and map extents are now `f64` (`glam::DVec2`). An `f32` resolves about half a metre at a UTM northing of 6,200,000 m, and a rolling grid's origin drifted by 1.8 cells after 1.4 km. Quantities local to a grid or a robot stay `f32`: ray directions, ranges, radii, yaw, costs and cell-space coordinates.

| Item | 0.2 | 0.3 |
| --- | --- | --- |
| `Pose2::position` | `Vec2` | `DVec2` |
| `Bounds::min`, `max` | `Vec2` | `DVec2` |
| `Footprint::transform` | `Vec<Vec2>` | `Vec<DVec2>` |
| `resize_map` (now `reset_to`), `update_origin` (now `move_to`), `update_center` (now `center_on`) | `f32`, `Vec2` | `f64`, `DVec2` |
| `raycast_dda`, `raycast_grid_step`, `line` | `origin: Vec2` | `origin: DVec2` |
| `polygon`, `polygon_value` | `&[Vec2]` | `&[DVec2]` |
| `RosMapMetadata::resolution`, `origin` | `f32`, `Vec3` | `f64`, `DVec3` |

Unchanged: `Pose2::yaw`, `Footprint::points` (robot frame), ray `dir` and `max_t`, `RayHit2D::hit_distance`, and `InflationConfig`. The world-to-cell conversions moved to `Lattice`; see [Cell conversions go through `Lattice`](#cell-conversions-go-through-lattice).

Most call sites change a constructor and nothing else:

```rust
// 0.2
let pose = Pose2::new(Vec2::new(5.0, 5.0), 0.0);
// 0.3
let pose = Pose2::new(DVec2::new(5.0, 5.0), 0.0);
```

To pass an `f32` vector where a world position is wanted, call `.as_dvec2()`; to go back, `.as_vec2()`.

### Cell positions are `IVec2`

A cell position is a signed `glam::IVec2`. Sizes and counts of cells stay unsigned: `size()` and the `size` of `resize_map` are unchanged.

| Item | 0.2 | 0.3 |
| --- | --- | --- |
| `get`, `get_mut`, `set`, `get_unchecked`, `get_unchecked_mut`, `grid[cell]` | take `UVec2` | take `IVec2` |
| `indexed_iter`, `indexed_iter_mut` | yield `(UVec2, _)` | yield `(IVec2, _)` |
| `reset_map` (now `clear_region`) | `lower`, `upper: UVec2` | `lower`, `upper: IVec2` |
| `from_fn` (was `new_with`) | `f(x: u32, y: u32)` | `f(cell: IVec2)` |
| `CellRegion::min`, `max`, `new`, `contains` | `UVec2` | `IVec2` |
| `LineStep::cell` | `UVec2` | `IVec2` |
| `PolygonIterator` | yields `UVec2` | yields `IVec2` |
| `RayHit2D::cell` | `UVec2` | `IVec2` |

The planning API, new in 0.3, uses `IVec2` for every cell: `plan`'s `start` and `goal`, `Path::cells`, `Path::shortcut`, `Move::cell`, `moves`, `passable_cost`, `line_passable`, `Regions::region` and `Regions::cells`. `TileGraph::plan`, `TileGraph::shortcut` and `TileCache::cost` do the same. Tile coordinates are positions too: `TileLayout::tile_of` and `tile_min` return an `IVec2`. `TileLayout::tile_size` and `tiles` stay `UVec2`.

A cell outside the grid, including one with a negative coordinate, gets `None` from `get`. `DenseGrid::contains(cell)` tests the bounds alone.

```rust
// 0.2
let grid = Costmap::new_with(info, |x, y| if x == 5 { COST_LETHAL } else { COST_FREE });
let cost = grid.get(UVec2::new(5, 2));
// 0.3
let grid = Costmap::from_fn(lattice, cells, |cell| if cell.x == 5 { COST_LETHAL } else { COST_FREE });
let cost = grid.get(IVec2::new(5, 2));
```

### Cell conversions go through `Lattice`

A `Lattice` places a grid's cells in the world: `anchor` is the lower-left corner of cell (0, 0) and `resolution` the cell size in metres. `DenseGrid::lattice` and `TiledGrid::lattice` return one. Its methods are Nav2's `worldToMap` and `mapToWorld` under names that say what they return. The `DenseGrid` and `TiledGrid` conversion methods are removed. `TiledGrid` is new in 0.3, so its rows matter only to code pinned to an earlier revision.

| before | 0.3 |
| --- | --- |
| `grid.world_to_map(p)` | `grid.lattice().cell_at(p)`, then `grid.get(cell)` |
| `grid.map_to_world(cell)` | `grid.lattice().cell_center(cell)` |
| `grid.world_to_map_continuous(p)` | `grid.lattice().to_cells(p)`, a `DVec2` |
| `grid.map_to_world_continuous(v)` | `grid.lattice().from_cells(v)`, takes a `DVec2` |
| `tiled.world_to_cell(p)` | `tiled.lattice().cell_at(p)` |
| `tiled.cell_origin(cell)` | `tiled.lattice().cell_corner(cell)` |
| `tiled.cell_center(cell)` | `tiled.lattice().cell_center(cell)` |

`cell_at` returns a cell for every position, rounding toward negative infinity; `get` returns `None` for a cell outside the grid, where `world_to_map` returned `None`. `to_cells` does no bounds check: where `world_to_map_continuous` returned `None`, test the result against `grid.cells()`. `lattice().cell_corner(cell)` gives the lower-left corner of a cell.

```rust
// 0.2
let cost = grid.world_to_map(position).and_then(|cell| grid.get(cell));
// 0.3
let cost = grid.get(grid.lattice().cell_at(position));
```

### A moved grid keeps its cells' names

A `DenseGrid` holds a rectangle of its lattice's cells, returned by `cells()`. A grid built with `CellRegion::from_size` holds the cells from (0, 0), as in 0.2. Two things differ:

- **`move_to` and `center_on` (0.2's `update_origin` and `update_center`) leave the lattice alone.** In 0.2 the first cell was (0, 0) after every move, so a cell's position changed as the grid rolled. Now the grid holds other cells and each keeps its position: after a 4-cell-wide grid moves one cell right, `cells()` is x 1..5 and `get(IVec2::new(0, y))` is `None`.
- **`TiledGrid::window(cells)` returns the tiled grid's cells.** The window's first cell is `cells.min`, where in 0.2 it was (0, 0).

`as_slice` is unchanged: row-major from the first cell held. `world_bounds().min` is the world corner of that first cell. Code that indexed a moved grid or a window from zero either reads the slice or adds `cells().min`:

```rust
// 0.2
let first = window.get(IVec2::ZERO);
// 0.3
let first = window.get(window.cells().min);
```

`clear_region`, `CellRegion` in `Layer::update_costs` and `project_into`, and the cells of `LineIterator`, `PolygonIterator`, `RayHit2D`, `Path` and `Regions` are all cells of the grid's lattice. `project_into` and the `merge_*` functions accept two grids that hold different rectangles of one lattice and write where they overlap.

`Layer::attach` takes the master grid (`&Costmap`) where it took a `&MapInfo`. `Layer::match_size` is removed; `LayeredCostmap` never called it.

### Windows are read through `CostWindows`

Every cost map answers one request: `CostWindows::window(cells)` returns the cells of a `CellRegion` as a `Costmap` on the map's lattice, with `COST_UNKNOWN` where the map holds nothing. `Costmap`, `TiledGrid<u8>` and, with the `geotiff` feature, `GeoTiffWindows` implement it.

| 0.2 | 0.3 |
| --- | --- |
| `tiled.window(min_cell, size)` | `tiled.window(CellRegion::sized(min_cell, size))` |
| `tiled.window_centered(center, size)` | `tiled.window(CellRegion::centered(tiled.lattice().cell_at(center), size))` |

`CellRegion::centered(cell, size)` puts `size / 2` cells below `cell` on each axis, as `window_centered` did, and moves the region inward at the ends of the `i32` cell range so it keeps its size. `CellRegion::grown(n)` adds `n` cells on every side.

`TileGraph` reads its tiles through the same trait; `TileSource` and `DenseTiles` are removed. The graph covers any rectangle of cells, not only those from (0, 0), and keeps the map's lattice:

```rust
// before
let mut source = DenseTiles::new(&map, options.tile_cells)?;
let graph = TileGraph::build(map.size(), map.lattice().resolution, options, &mut source)?;
let mut tiles = TileCache::new(DenseTiles::new(&map, options.tile_cells)?, &graph, 64);
// 0.3
let graph = TileGraph::build(&mut &map, map.cells(), options)?;
let mut tiles = TileCache::new(&map, &graph, 64)?;
```

- `TileCache::new` returns a `Result`: it fails if the map is not on the graph's lattice.
- `TileGraph::resolution()` is `TileGraph::lattice().resolution`.
- `TileLayout::new` takes a `CellRegion`; `TileLayout::size()` is `TileLayout::cells().size()`.
- A source that changed costs, such as one that inflates, implements `CostWindows` and reads a grown window from the map below it.
- A graph stored by `write_to` before this change does not read back; build it again.

In `costmap_ros`, the `MapSource` trait, `SourceError` and `TileStats` are removed. The server reads any `CostWindows` map; `CostWindows::window_around(center, size)` cuts the window it publishes. `GeoTiffSource` implements `CostWindows` and its `stats()` returns `costmap::ChunkStats`.

### Route planning moved from `costmap_ros` to `costmap`

`costmap_ros` now holds only message conversion, pose tracking, publishing decisions and the route action server. The planner and the window cut around a pose are in `costmap`, with no ROS dependency.

| `costmap_ros` 0.1 | `costmap` 0.3 |
| --- | --- |
| `costmap_ros::RoutePlanner`, `RouteOptions`, `Route`, `RouteError` | `costmap::RoutePlanner`, `RouteOptions`, `Route`, `RouteError` |
| `costmap_ros::route::graph_path` | `costmap::planning::route::graph_path` |
| `costmap_ros::window_around(&mut map, center, size)` | `map.window_around(center, size)`, a provided method of `CostWindows` |
| `cargo run -p costmap_ros --example plan_route -- --map M --start X,Y --goal X,Y` | `cargo run --features geotiff --example plan_route -- M X,Y X,Y` |

- `RoutePlanner::open` reads `.tif` and `.tiff` only with the `geotiff` feature; `costmap_ros` enables it.
- `RoutePlanner::open` no longer logs. `RoutePlanner::origin()` returns a `GraphOrigin`: the graph was read from its stored file, built and stored, built but not stored (with the error), or built from a map in memory.
- `InflatedWindows::new(map, radius_m, inscribed_radius_m, cost_scaling_factor)` is the `CostWindows` map the planner reads: each window is read with the margin inflation needs and inflated as `Costmap::inflate` inflates it.
- A graph stored beside a map by `costmap_ros` is built again on the next start: its fingerprint now carries the `costmap` version.

### `StaticLayer` replaces `TiledMapLayer`

`StaticLayer<M>` takes any `CostWindows` map, owned, where `TiledMapLayer` took an `Arc<TiledGrid<u8>>`. A map on another resolution or sub-cell offset than the master is resampled instead of rejected, and `set_transform` places a map in another frame.

| before | 0.3 |
| --- | --- |
| `TiledMapLayer::new(Arc::new(tiles), policy)` | `StaticLayer::new(tiles, policy)` |
| `layer.grid()` | `layer.map()` |
| `layer.grid_mut()` | `layer.map_mut()` |
| `layered.layer_mut::<TiledMapLayer>(id)` | `layered.layer_mut::<StaticLayer<TiledGrid<u8>>>(id)` |

- The layer rewrites the whole master each update, where `TiledMapLayer` rewrote the loaded chunks.
- A failed read of the map leaves the master at its fill value; `take_error` returns the error.
- `ProjectionLayer` resamples a source on another lattice; `add_layer` no longer rejects it.

### `LayeredCostmap::add_layer` returns a `Result`

`add_layer` calls the new `Layer::attach` and returns its error, so a layer that cannot work with the costmap is rejected when it is added.

```rust
// 0.2
let id = layered.add_layer(Box::new(layer));
// 0.3
let id = layered.add_layer(Box::new(layer))?;
```

Existing `Layer` implementations compile unchanged: `attach` has a default that accepts.

### `VoxelError` is now `CostmapError`, and non-exhaustive

The error type is named for the crate. `VoxelError` remains as a deprecated alias and will be removed in 0.4.

A `match` on `CostmapError` needs a wildcard arm. The enum gains `InvalidArgument`, `Unsupported` and, with the `geotiff` feature, `Tiff`.

### Removed

- The `viewer` feature and its `pixels` and `winit` dependencies. No code used it.

### Dependencies

- glam 0.30 to 0.34. Types such as `Vec2` in this crate's API are glam's, so a dependent crate must depend on `glam = "0.34"`.
- rerun 0.29 to 0.34, behind the `rerun` feature.
