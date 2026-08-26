#!/usr/bin/env python3

"""Convert a small OpenStreetMap XML export to lightweight GeoJSON."""

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET


AREA_KEYS = {'building', 'landuse', 'leisure', 'amenity'}
AREA_NATURAL_VALUES = {'water', 'wood', 'scrub', 'grassland', 'wetland'}
MAJOR_HIGHWAYS = {
    'motorway', 'trunk', 'primary', 'secondary',
    'motorway_link', 'trunk_link', 'primary_link', 'secondary_link',
}


def tags_for(element: ET.Element) -> dict[str, str]:
    return {
        tag.attrib['k']: tag.attrib.get('v', '')
        for tag in element.findall('tag')
        if 'k' in tag.attrib
    }


def display_name(tags: dict[str, str]) -> str:
    return tags.get('name:zh') or tags.get('name') or ''


def is_area(tags: dict[str, str], closed: bool) -> bool:
    if not closed or tags.get('area') == 'no':
        return False
    if tags.get('area') == 'yes' or AREA_KEYS.intersection(tags):
        return True
    return tags.get('natural') in AREA_NATURAL_VALUES


def map_style(tags: dict[str, str], polygon: bool) -> str:
    if tags.get('natural') == 'water' or 'water' in tags:
        return 'water'
    if 'waterway' in tags:
        return 'waterway'
    if 'building' in tags:
        return 'building'
    if 'highway' in tags:
        return 'road_major' if tags['highway'] in MAJOR_HIGHWAYS else 'road'
    if 'railway' in tags:
        return 'railway'
    if polygon and (
        tags.get('landuse') in {'forest', 'grass', 'meadow', 'farmland'}
        or tags.get('leisure') in {'park', 'nature_reserve', 'pitch'}
        or tags.get('natural') in {'wood', 'scrub', 'grassland', 'wetland'}
    ):
        return 'green'
    return 'area' if polygon else 'line'


def properties(osm_type: str, osm_id: str, tags: dict[str, str], polygon: bool) -> dict:
    return {
        'osm_type': osm_type,
        'osm_id': osm_id,
        'name': display_name(tags),
        'map_style': map_style(tags, polygon),
    }


def convert(input_path: Path) -> dict:
    root = ET.parse(input_path).getroot()
    bounds = root.find('bounds')
    bbox = None
    if bounds is not None:
        bbox = [
            float(bounds.attrib['minlon']),
            float(bounds.attrib['minlat']),
            float(bounds.attrib['maxlon']),
            float(bounds.attrib['maxlat']),
        ]

    nodes: dict[str, tuple[float, float]] = {}
    node_tags: dict[str, dict[str, str]] = {}
    for node in root.findall('node'):
        node_id = node.attrib['id']
        nodes[node_id] = (
            float(node.attrib['lon']),
            float(node.attrib['lat']),
        )
        tags = tags_for(node)
        if tags:
            node_tags[node_id] = tags

    features = []
    for node_id, tags in node_tags.items():
        if not display_name(tags) and not {
            'amenity', 'tourism', 'shop', 'natural', 'historic'
        }.intersection(tags):
            continue
        features.append({
            'type': 'Feature',
            'properties': properties('node', node_id, tags, False),
            'geometry': {
                'type': 'Point',
                'coordinates': list(nodes[node_id]),
            },
        })

    skipped_ways = 0
    for way in root.findall('way'):
        coordinates = [
            nodes[ref.attrib['ref']]
            for ref in way.findall('nd')
            if ref.attrib.get('ref') in nodes
        ]
        if len(coordinates) < 2:
            skipped_ways += 1
            continue
        tags = tags_for(way)
        if not tags:
            continue
        closed = len(coordinates) >= 4 and coordinates[0] == coordinates[-1]
        polygon = is_area(tags, closed)
        geometry = {
            'type': 'Polygon' if polygon else 'LineString',
            'coordinates': [coordinates] if polygon else coordinates,
        }
        features.append({
            'type': 'Feature',
            'properties': properties('way', way.attrib['id'], tags, polygon),
            'geometry': geometry,
        })

    document = {
        'type': 'FeatureCollection',
        'features': features,
        'metadata': {
            'source': str(input_path),
            'node_count': len(nodes),
            'feature_count': len(features),
            'skipped_way_count': skipped_ways,
            'ignored_relation_count': len(root.findall('relation')),
        },
    }
    if bbox is not None:
        document['bbox'] = bbox
    return document


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()

    document = convert(args.input.expanduser().resolve())
    output_path = args.output.expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(
        json.dumps(document, ensure_ascii=False, separators=(',', ':')),
        encoding='utf-8',
    )
    print(
        f"wrote {len(document['features'])} features to {output_path}"
    )


if __name__ == '__main__':
    main()
