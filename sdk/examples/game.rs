#[path = "../bindings/nav.rs"]
mod nav;
use nav::{ActorMove, Edit, Grid, Point, Query, FOUR_WAY, LIMIT, NONE, QUERY_ONLY, STALE, TERRAIN};

fn main() -> Result<(), i32> {
    let mut click = Grid::new(64, 32, QUERY_ONLY, &[0; 2048], &[])?;
    assert!(click.costs().is_empty() && click.next_map().is_empty());
    assert!(click.direction_codes().is_empty());
    let mut query = Query::new(2048)?;
    assert_eq!(query.find_path(&click, 0, 650, &mut []), Ok((11, 140)));
    query.begin(&click, 0, 650)?;
    assert!(!query.pump(&click, 1)?);
    while !query.pump(&click, 4)? {}
    assert_eq!(query.result(&click, &mut []), Ok((11, 140)));
    click.patch(&[Edit {
        cell: 650,
        value: 1,
    }])?;
    assert_eq!(query.pump(&click, 1), Err(STALE));
    assert_eq!(query.find_path(&click, 0, 650, &mut []), Ok((0, NONE)));
    let mut grid = Grid::for_loading(64, 32, 0, 1, 2)?;
    grid.begin_build(&[63, 2047])?;
    for first in (0..2048).step_by(512) {
        grid.write_tiles(first, &[0; 512])?;
    }
    while !grid.pump(128)? {
        assert!(grid.costs().is_empty());
    }
    let mut actors = [0, 64, 1024];
    let mut headings = [Point::default(); 3];
    let door = Edit { cell: 30, value: 1 };
    grid.begin_update(&[door], &[])?;
    assert!(!grid.pump(1)?);
    grid.cancel_update();
    assert_ne!(grid.next_map()[30], NONE);
    grid.begin_update(&[door], &[])?;
    while !grid.pump(128)? {}
    assert_eq!(grid.next_map()[30], NONE);
    assert_eq!(grid.costs()[30], NONE);
    assert_eq!(grid.direction_codes()[30], 4);
    let mut codes = [0; 3];
    grid.codes(&actors, &mut codes)?;
    assert_ne!(codes[1], 4);
    grid.update_codes(
        &[ActorMove {
            slot: 1,
            cell: NONE,
        }],
        &mut codes,
    )?;
    assert_eq!(codes[0], grid.direction_codes()[0]);
    assert_eq!(codes[1], 4);
    assert!(grid
        .update_codes(&[ActorMove { slot: 3, cell: 0 }], &mut codes)
        .is_err());
    assert!(grid.directions(&actors, &mut headings[..2]).is_err());
    for _ in 0..80 {
        grid.directions(&actors, &mut headings)?;
        grid.advance(&mut actors)?;
    }
    assert!(actors.iter().all(|&v| v == 63 || v == 2047));
    std::thread::scope(|scope| {
        for row in 0..4 {
            let g = &grid;
            scope.spawn(move || {
                let mut q = Query::new(512).unwrap();
                let mut cells = [0; 12];
                let origin = row * 64;
                assert_eq!(
                    q.find_path(g, origin, origin + 650, &mut cells),
                    Ok((11, 140))
                );
                assert_eq!(cells[10], origin + 650);
            });
        }
    });
    grid.retarget(&[0])?;
    assert_eq!(grid.costs()[0], 0);
    let weighted = Grid::new(4, 2, FOUR_WAY | TERRAIN, &[1, 15, 1, 1, 1, 1, 1, 1], &[3])?;
    assert_eq!(weighted.next_map()[0], 4);
    assert_eq!(
        Query::new(1)?.find_path(&weighted, 0, 3, &mut []),
        Err(LIMIT)
    );
    println!("PASS Rust batch, shared map views and four independent queries");
    Ok(())
}
