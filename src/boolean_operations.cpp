//#define BOOLEAN_OPERATIONS_ENABLE_DEBUG

#include "shape/boolean_operations.hpp"

#include "shape/equalize.hpp"
#include "shape/intersection_tree.hpp"
#include "shape/clean.hpp"
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
#include "shape/writer.hpp"
#endif

#include "optimizationtools/containers/doubly_indexed_map.hpp"

#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
#include <iostream>
#endif
#include <fstream>

using namespace shape;

namespace
{

enum class BooleanOperation
{
    Union,
    Intersection,
    Difference,
    SymmetricDifference,
    OutlineExtraction,
    FaceExtraction,
};

using ComponentId = int64_t;

struct SplittedElement
{
    ShapeElement element;

    ShapePos orig_shape_id = -1;

    bool original_direction = true;

    /**
     * Whether the element is part of a bridge between two components; such
     * an element is not on the boundary of its original shape.
     */
    bool is_component_bridge = false;

    /**
     * Whether the element is on the boundary of each of its original shapes
     * as many times in both directions, for example the common edge of two
     * holes of a shape. It doesn't separate the inside from the outside of
     * any of them.
     */
    bool is_cancelled = false;
};

bool operator==(
        const SplittedElement& element_1,
        const SplittedElement& element_2)
{
    if (element_1.element.type == ShapeElementType::CircularArc
            && element_1.element.orientation == ShapeElementOrientation::Full) {
        return (element_1.element == element_2.element
                && element_1.original_direction == element_2.original_direction);
    } else {
        return element_1.element == element_2.element;
    }
}

bool operator<(
        const SplittedElement& element_1,
        const SplittedElement& element_2)
{
    if (element_1.element.type != element_2.element.type)
        return element_1.element.type < element_2.element.type;
    if (element_1.element.start.x != element_2.element.start.x)
        return element_1.element.start.x < element_2.element.start.x;
    if (element_1.element.start.y != element_2.element.start.y)
        return element_1.element.start.y < element_2.element.start.y;
    if (element_1.element.end.x != element_2.element.end.x)
        return element_1.element.end.x < element_2.element.end.x;
    if (element_1.element.end.y != element_2.element.end.y)
        return element_1.element.end.y < element_2.element.end.y;
    if (element_1.element.type == ShapeElementType::CircularArc) {
        if (element_1.element.center.x != element_2.element.center.x)
            return element_1.element.center.x < element_2.element.center.x;
        if (element_1.element.center.y != element_2.element.center.y)
            return element_1.element.center.y < element_2.element.center.y;
        if (element_1.element.orientation != element_2.element.orientation)
            return element_1.element.orientation < element_2.element.orientation;
    }
    return false;
}

struct ComputeSplittedElementsOutput
{
    ComputeSplittedElementsOutput(ShapePos number_of_shapes):
        shape_component_ids(number_of_shapes, number_of_shapes) { }

    std::vector<std::vector<SplittedElement>> components_splitted_elements;

    optimizationtools::DoublyIndexedMap shape_component_ids;
};

struct ElementToSplit
{
    ShapePos orig_shape_id = -1;

    bool is_component_bridge = false;
};

struct ComponentBridge
{
    ShapeElement element;
    ShapePos orig_shape_id = -1;
};

/**
 * Find a horizontal bridge connecting the leftmost boundary point of
 * inner_component_id to the nearest boundary of outer_component_id to its
 * left.  Used to merge two non-intersecting components into a single planar
 * graph component.
 */
ComponentBridge find_component_bridge(
        ComponentId inner_component_id,
        ComponentId outer_component_id,
        const std::vector<ShapeWithHoles>& shapes,
        const std::vector<ShapeElement>& elements_tmp,
        const std::vector<ElementToSplit>& elements_info,
        const optimizationtools::DoublyIndexedMap& shape_component_ids)
{
    // Find the leftmost boundary point of inner_component_id.
    ComponentBridge bridge;
    Point bridge_end = {std::numeric_limits<LengthDbl>::infinity(), 0};
    for (ShapePos shape_pos = 0;
            shape_pos < (ShapePos)shapes.size();
            ++shape_pos) {
        if (!shape_component_ids.contains(shape_pos))
            continue;
        if (shape_component_ids[shape_pos] != inner_component_id)
            continue;
        auto furthest_points
            = shapes[shape_pos].shape.compute_furthest_points(90);
        if (strictly_greater(bridge_end.x, furthest_points.second.point.x))
            bridge_end = furthest_points.second.point;
    }

    // Find the AABB of the outer component to bound the ray.
    // Also pick a shape from the outer component for orig_shape_id, so that
    // the bridge belongs to the outer component. The bridge is not on the
    // boundary of this shape, so it is not used to decide which shapes a face
    // is inside.
    LengthDbl outer_x_min = std::numeric_limits<LengthDbl>::infinity();
    for (ShapePos shape_pos = 0;
            shape_pos < (ShapePos)shapes.size();
            ++shape_pos) {
        if (!shape_component_ids.contains(shape_pos))
            continue;
        if (shape_component_ids[shape_pos] != outer_component_id)
            continue;
        if (bridge.orig_shape_id == -1)
            bridge.orig_shape_id = shape_pos;
        AxisAlignedBoundingBox aabb = shapes[shape_pos].compute_min_max();
        if (aabb.x_min < outer_x_min)
            outer_x_min = aabb.x_min;
    }

    // Shoot a horizontal ray leftward from bridge_end to the outer component's
    // left boundary, and find the nearest intersection.
    ShapeElement ray = build_line_segment(
            {outer_x_min, bridge_end.y},
            bridge_end);

    LengthDbl x_max = -std::numeric_limits<LengthDbl>::infinity();
    Point bridge_start = bridge_end;
    for (ElementPos element_pos = 0;
            element_pos < (ElementPos)elements_tmp.size();
            ++element_pos) {
        ShapePos sp = elements_info[element_pos].orig_shape_id;
        if (!shape_component_ids.contains(sp))
            continue;
        if (shape_component_ids[sp] != outer_component_id)
            continue;
        ShapeElementIntersectionsOutput intersections
            = compute_intersections(ray, elements_tmp[element_pos]);
        for (const Point& point: intersections.proper_intersections) {
            if (strictly_lesser(point.x, bridge_end.x)
                    && strictly_greater(point.x, x_max)) {
                x_max = point.x;
                bridge_start = point;
            }
        }
        for (const Point& point: intersections.improper_intersections) {
            if (strictly_lesser(point.x, bridge_end.x)
                    && strictly_greater(point.x, x_max)) {
                x_max = point.x;
                bridge_start = point;
            }
        }
    }

    bridge.element = build_line_segment(bridge_start, bridge_end);
    return bridge;
}

/**
 * Bridge inner_component_id into outer_component_id: connects the two
 * components into a single planar graph component (as a slit with no area
 * of its own) so the face-tracing algorithm can walk both boundaries in one
 * pass. Every shape keeps its real boundary in the arrangement, so
 * is_inside is computed normally for both components instead of assuming
 * one of them is trivially satisfied.
 */
void bridge_components(
        ComponentId inner_component_id,
        ComponentId outer_component_id,
        const std::vector<ShapeWithHoles>& shapes,
        std::vector<ShapeElement>& elements,
        std::vector<ElementToSplit>& elements_info,
        std::vector<std::vector<Point>>& elements_intersections,
        optimizationtools::DoublyIndexedMap& shape_component_ids)
{
    ComponentBridge bridge = find_component_bridge(
            inner_component_id,
            outer_component_id,
            shapes,
            elements,
            elements_info,
            shape_component_ids);

    ElementPos bridge_pos = elements.size();
    elements.push_back(bridge.element);
    {
        ElementToSplit element_info;
        element_info.orig_shape_id = bridge.orig_shape_id;
        element_info.is_component_bridge = true;
        elements_info.push_back(element_info);
    }
    elements_intersections.push_back({});

    // Compute intersections of the bridge with all existing
    // elements so planar graph nodes are consistent.
    for (ElementPos element_pos = 0;
            element_pos < bridge_pos;
            ++element_pos) {
        ShapeElementIntersectionsOutput bridge_intersections
            = compute_intersections(
                    bridge.element, elements[element_pos]);
        for (const ShapeElement& overlapping_part:
                bridge_intersections.overlapping_parts) {
            elements_intersections[bridge_pos].push_back(
                    overlapping_part.start);
            elements_intersections[bridge_pos].push_back(
                    overlapping_part.end);
            elements_intersections[element_pos].push_back(
                    overlapping_part.start);
            elements_intersections[element_pos].push_back(
                    overlapping_part.end);
        }
        for (const Point& point:
                bridge_intersections.proper_intersections) {
            elements_intersections[bridge_pos].push_back(point);
            elements_intersections[element_pos].push_back(point);
        }
        for (const Point& point:
                bridge_intersections.improper_intersections) {
            elements_intersections[bridge_pos].push_back(point);
            elements_intersections[element_pos].push_back(point);
        }
    }

    // Merge inner_component_id into outer_component_id.
    while (shape_component_ids.number_of_elements(inner_component_id) > 0) {
        shape_component_ids.set(
                *shape_component_ids.begin(inner_component_id),
                outer_component_id);
    }
}


ComputeSplittedElementsOutput compute_splitted_elements(
        const std::vector<ShapeWithHoles>& shapes,
        BooleanOperation boolean_operation)
{
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
    std::cout << "compute_splitted_elements"
        " shapes.size() " << shapes.size() << std::endl;
#endif
    //for (const ShapeWithHoles& shape: shapes) {
    //    std::cout << shape.to_string(2)
    //        << shape.shape.compute_area()
    //        << std::endl;
    //}

    ComputeSplittedElementsOutput output(shapes.size());

    std::vector<ShapeElement> elements;
    std::vector<ElementToSplit> elements_info;
    for (ShapePos shape_pos = 0;
            shape_pos < (ShapePos)shapes.size();
            ++shape_pos) {
        const ShapeWithHoles& shape = shapes[shape_pos];
        for (ShapePos hole_pos = 0;
                hole_pos <= shape.holes.size();
                ++hole_pos) {
            const Shape& hole = (hole_pos == (ShapePos)shape.holes.size())?
                shape.shape:
                shape.holes[hole_pos];
            for (ElementPos element_pos = 0;
                    element_pos < (ElementPos)hole.elements.size();
                    ++element_pos) {
                ShapeElement element = hole.elements[element_pos];
                if (element.type == shape::ShapeElementType::CircularArc
                        && !(element.start == element.end)) {
                    element.center = element.recompute_center();
                }
                if (hole_pos == (ShapePos)shape.holes.size()) {
                    elements.push_back(element);
                } else if (element.type == ShapeElementType::CircularArc
                        && element.orientation == ShapeElementOrientation::Full) {
                    // Reversing a full circle doesn't change its orientation,
                    // and full circles are split into anticlockwise arcs. So
                    // a hole made of a full circle is split here into two
                    // clockwise half circles.
                    Point antipode = 2 * element.center - element.start;
                    elements.push_back(build_circular_arc(
                                element.start,
                                antipode,
                                element.center,
                                ShapeElementOrientation::Clockwise));
                    ElementToSplit element_info;
                    element_info.orig_shape_id = shape_pos;
                    elements_info.push_back(element_info);
                    elements.push_back(build_circular_arc(
                                antipode,
                                element.start,
                                element.center,
                                ShapeElementOrientation::Clockwise));
                } else {
                    elements.push_back(element.reverse());
                }
                ElementToSplit element_info;
                element_info.orig_shape_id = shape_pos;
                elements_info.push_back(element_info);
            }
        }
        std::vector<ShapeElement> bridges = find_holes_bridges(shape);
        for (const ShapeElement& element: bridges) {
            {
                elements.push_back(element);
                ElementToSplit element_info;
                element_info.orig_shape_id = shape_pos;
                elements_info.push_back(element_info);
            }
            {
                elements.push_back(element.reverse());
                ElementToSplit element_info;
                element_info.orig_shape_id = shape_pos;
                elements_info.push_back(element_info);
            }
        }
    }
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
    std::cout << "elements" << std::endl;
    for (const ShapeElement& element: elements)
        std::cout << element.to_string() << std::endl;
    std::cout << "elements end" << std::endl;
#endif

    // Equalize element endpoints before computing intersections, so that
    // near-coincident vertices from different shapes (e.g. slightly
    // different simplifications of what should be the same physical
    // boundary point) become exactly coincident before any pairwise
    // intersection test runs. Without this, two edges that are "meant" to
    // be collinear/coincident but aren't bit-exact can each independently
    // pass or fail the intersection tests' tolerance-based collinearity
    // check, so a proper crossing found against one of them isn't found
    // against the other -- even though the later equalize_points pass
    // (below) still merges their endpoints into the same graph vertex
    // regardless, silently creating an inconsistent arrangement where one
    // edge is split at a point lying on its interior and the other,
    // sharing that same (post-equalization) vertex, isn't.
    {
        std::vector<Point*> equalize_to_orig;
        std::vector<Point> equalize_input;
        for (ElementPos element_pos = 0;
                element_pos < (ElementPos)elements.size();
                ++element_pos) {
            ShapeElement& element = elements[element_pos];
            equalize_input.push_back(element.start);
            equalize_to_orig.push_back(&element.start);
            equalize_input.push_back(element.end);
            equalize_to_orig.push_back(&element.end);
            if (element.type == ShapeElementType::CircularArc) {
                equalize_input.push_back(element.center);
                equalize_to_orig.push_back(&element.center);
            }
        }
        std::vector<Point> equalize_output = equalize_points(equalize_input);
        for (ElementPos pos = 0; pos < (ElementPos)equalize_output.size(); ++pos)
            *equalize_to_orig[pos] = equalize_output[pos];
        // Start, end and center were just equalized independently, which
        // can desynchronize a CircularArc's center from its (now snapped)
        // start/end; recompute it so intersection tests downstream see a
        // geometrically consistent arc.
        for (ShapeElement& element: elements) {
            if (element.type == ShapeElementType::CircularArc
                    && !(element.start == element.end)) {
                element.center = element.recompute_center();
            }
        }
    }

    IntersectionTree intersection_tree({}, elements, {});
    std::vector<ElementElementIntersection> intersections
        = intersection_tree.compute_intersecting_elements(false);
    std::vector<std::vector<Point>> elements_intersections(elements.size());
    for (ShapePos shape_pos = 0;
            shape_pos < (ShapePos)shapes.size();
            ++shape_pos) {
        output.shape_component_ids.set(shape_pos, shape_pos);
    }
    for (const ElementElementIntersection& intersection: intersections) {
        // Update output.shape_component_ids.
        ShapePos shape_pos_1 = elements_info[intersection.element_id_1].orig_shape_id;
        ShapePos shape_pos_2 = elements_info[intersection.element_id_2].orig_shape_id;
        ComponentId component_id_1 = output.shape_component_ids[shape_pos_1];
        ComponentId component_id_2 = output.shape_component_ids[shape_pos_2];
        if (component_id_1 != component_id_2) {
            for (ShapePos shape_pos = 0;
                    shape_pos < (ShapePos)shapes.size();
                    ++shape_pos) {
                if (output.shape_component_ids[shape_pos] == component_id_2)
                    output.shape_component_ids.set(shape_pos, component_id_1);
            }
        }

        //if (!intersections.empty()) {
        //    std::cout << "element_1 " << intersection.element_id_1 << " " << elements[intersection.element_id_1].to_string() << std::endl;
        //    std::cout << "element_2 " << intersection.element_id_2 << " " << elements[intersection.element_id_2].to_string() << std::endl;
        //}
        for (const ShapeElement& overlapping_part: intersection.intersections.overlapping_parts) {
            elements_intersections[intersection.element_id_1].push_back(overlapping_part.start);
            elements_intersections[intersection.element_id_1].push_back(overlapping_part.end);
            elements_intersections[intersection.element_id_2].push_back(overlapping_part.start);
            elements_intersections[intersection.element_id_2].push_back(overlapping_part.end);
        }
        for (const Point& point: intersection.intersections.improper_intersections) {
            elements_intersections[intersection.element_id_1].push_back(point);
            elements_intersections[intersection.element_id_2].push_back(point);
        }
        for (const Point& point: intersection.intersections.proper_intersections) {
            elements_intersections[intersection.element_id_1].push_back(point);
            elements_intersections[intersection.element_id_2].push_back(point);
        }
    }

    // For each pair of connected component, check if one is strictly inside the
    // other.
    IntersectionTree intersection_tree_2(shapes, {}, {});
    optimizationtools::IndexedSet intersecting_compooents(shapes.size());
    for (ComponentId component_id = 0;
            component_id < (ComponentId)shapes.size();
            ++component_id) {
        if (output.shape_component_ids.number_of_elements(component_id) == 0)
            continue;

#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
        std::cout << "component_id " << component_id << std::endl;
        for (auto it_shape = output.shape_component_ids.begin(component_id);
                it_shape != output.shape_component_ids.end(component_id);
                ++it_shape) {
            std::cout << " " << *it_shape;
        }
        std::cout << std::endl;
#endif

        // Check if it is inside another component.
        IntersectionTree::IntersectOutput it_output = intersection_tree_2.intersect(
                shapes[*(output.shape_component_ids.begin(component_id))].find_point_strictly_inside(),
                false);
        intersecting_compooents.clear();
        for (ShapePos shape_id: it_output.shape_ids) {
            if (!output.shape_component_ids.contains(shape_id))
                continue;
            ComponentId component_2_id = output.shape_component_ids[shape_id];
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
            std::cout << "shape_id " << shape_id
                << " component_2_id " << component_2_id
                << std::endl;
#endif
            if (component_2_id != component_id)
                intersecting_compooents.add(component_2_id);
        }
        for (ComponentId component_2_id: intersecting_compooents) {
            // Find a point on the outline of the component.
            Point point = shapes[*(output.shape_component_ids.begin(component_2_id))].shape.elements.front().start;
            // Check if the point is contained inside the first component.
            IntersectionTree::IntersectOutput it_output_2 = intersection_tree_2.intersect(point, false);
            bool contained = false;
            for (ShapePos shape_id: it_output_2.shape_ids) {
                ComponentId component_3_id = output.shape_component_ids[shape_id];
                if (component_3_id == component_id)
                    contained = true;
            }
            // If the point is contained, then the first component contains the
            // second one.
            // We do nothing here since the first component might contain the
            // second one while we don't get here, since the point drawn inside
            // the first component could not be inside the second component in
            // this case.
            if (contained)
                continue;
            // The first component is contained inside the second component.
            // - union: remove first component
            // - intersection: remove second component
            // - difference: replace second component by first and remove first
            // - symmetric difference: bridge the two components
            switch (boolean_operation) {
            case BooleanOperation::Union: {
                while (output.shape_component_ids.number_of_elements(component_id) > 0) {
                    output.shape_component_ids.set(
                            *output.shape_component_ids.begin(component_id),
                            shapes.size());
                }
                break;
            } case BooleanOperation::Intersection: {
                // component_id is strictly inside component_2_id with no
                // shared boundary. Bridge them into one arrangement (as for
                // Difference below) so every shape's real boundary is still
                // traced and is_inside is computed normally for both
                // components, instead of assuming component_2_id is
                // trivially satisfied and dropping it outright.
                bridge_components(
                        component_id,
                        component_2_id,
                        shapes,
                        elements,
                        elements_info,
                        elements_intersections,
                        output.shape_component_ids);
                break;
            } case BooleanOperation::Difference: {
                // component_id is strictly inside component_2_id.
                // Bridge the two components so the planar graph can represent
                // the subtractor as a hole in the base.
                bridge_components(
                        component_id,
                        component_2_id,
                        shapes,
                        elements,
                        elements_info,
                        elements_intersections,
                        output.shape_component_ids);
                break;
            } case BooleanOperation::SymmetricDifference: {
                // Same as Intersection/Difference above: bridge_components
                // only connects the two components into one planar-graph
                // component so the face-tracer can enumerate the faces
                // between them; it doesn't itself encode any
                // operation-specific meaning. The actual symmetric-
                // difference semantics (is_inside_1 != is_inside_2) are
                // applied per-face further down, regardless of how the
                // components got connected, so bridging them here is all
                // that's needed.
                bridge_components(
                        component_id,
                        component_2_id,
                        shapes,
                        elements,
                        elements_info,
                        elements_intersections,
                        output.shape_component_ids);
                break;
            } case BooleanOperation::OutlineExtraction: {
                throw std::logic_error(
                        FUNC_SIGNATURE + ": "
                        "not implemented.");
                break;
            } case BooleanOperation::FaceExtraction: {
                throw std::logic_error(
                        FUNC_SIGNATURE + ": "
                        "not implemented.");
                break;
            }
            }
        }
    }

    // Equalize points.
    std::vector<Point*> equalize_to_orig;
    std::vector<Point> equalize_input;
    std::vector<ShapeElement> elements_tmp = elements;
    for (ElementPos element_pos = 0;
            element_pos < (ElementPos)elements.size();
            ++element_pos) {
        ShapeElement& element = elements_tmp[element_pos];
        equalize_input.push_back(element.start);
        equalize_to_orig.push_back(&element.start);
        equalize_input.push_back(element.end);
        equalize_to_orig.push_back(&element.end);
        if (element.type == ShapeElementType::CircularArc) {
            equalize_input.push_back(element.center);
            equalize_to_orig.push_back(&element.center);
        }
        for (Point& intersection: elements_intersections[element_pos]) {
            equalize_input.push_back(intersection);
            equalize_to_orig.push_back(&intersection);
        }
    }
    std::vector<Point> equalize_output = equalize_points(equalize_input);
    for (ElementPos pos = 0; pos < (ElementPos)equalize_output.size(); ++pos)
        *equalize_to_orig[pos] = equalize_output[pos];

    // Build splitted elements.
    output.components_splitted_elements = std::vector<std::vector<SplittedElement>>(shapes.size());
    for (ElementPos element_pos = 0;
            element_pos < (ElementPos)elements.size();
            ++element_pos) {
        ShapeElement element = elements_tmp[element_pos];
        ShapePos shape_pos = elements_info[element_pos].orig_shape_id;
        if (!output.shape_component_ids.contains(shape_pos))
            continue;
        ComponentId component_id = output.shape_component_ids[shape_pos];
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
        std::cout << "element_pos " << element_pos
            << " " << element.to_string()
            << " shape_pos " << shape_pos
            << " component_id " << component_id
            << std::endl;
#endif

        // A Full circle with exactly one intersection point cannot be split into
        // two arcs. Add the antipodal point as a fake second split point so the
        // existing splitting logic produces two proper anticlockwise arcs.
        auto& intersections = elements_intersections[element_pos];
        const bool has_single_distinct_intersection =
                !intersections.empty()
                && std::all_of(
                        intersections.begin(),
                        intersections.end(),
                        [&intersections](const Point& q) {
                            return equal(q, intersections.front());
                        });
        if (element.type == ShapeElementType::CircularArc
                && element.orientation == ShapeElementOrientation::Full
                && has_single_distinct_intersection) {
            const Point& p = intersections.front();
            intersections.push_back({
                2 * element.center.x - p.x,
                2 * element.center.y - p.y});
        }

        // Sort intersection points of this element.
        std::sort(
                intersections.begin(),
                intersections.end(),
                [&element](
                    const Point& point_1,
                    const Point& point_2)
                {
                    return element.length(point_1) < element.length(point_2);
                });
        // Create new elements.
        if (element.type == ShapeElementType::CircularArc
                && element.orientation == ShapeElementOrientation::Full
                && !intersections.empty()) {
            element.start = intersections.front();
            element.end = intersections.front();
        }

        bool first = true;
        for (const Point& point_cur: intersections) {
            // Skip segment ends and duplicated intersections.
            if (point_cur == element.start
                    || point_cur == element.end) {
                continue;
            }
            if (equal(point_cur, element.start)
                    || equal(point_cur, element.end)) {
                throw std::logic_error(
                        FUNC_SIGNATURE + ": "
                        "element_pos: " + std::to_string(element_pos) + "; "
                        "element: " + element.to_string() + "; "
                        "point_cur: " + point_cur.to_string() + ".");
            }

            if (first
                    && element.type == ShapeElementType::CircularArc
                    && element.orientation == ShapeElementOrientation::Full) {
                first = false;

                ShapeElement e;
                e.type = ShapeElementType::CircularArc;
                e.start = element.start;
                e.end = point_cur;
                e.center = element.center;
                e.orientation = ShapeElementOrientation::Anticlockwise;

                element.start = point_cur;
                element.orientation = ShapeElementOrientation::Anticlockwise;

                SplittedElement new_element;
                new_element.element = e;
                new_element.orig_shape_id = shape_pos;
                new_element.is_component_bridge = elements_info[element_pos].is_component_bridge;
                new_element.original_direction = true;
                output.components_splitted_elements[component_id].push_back(new_element);

#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
                std::cout << "  - " << point_cur.to_string() << std::endl;
                std::cout << "    " << output.components_splitted_elements[component_id].size() - 1 << " " << new_element.element.to_string() << std::endl;
                std::cout << "    length " << new_element.element.length() << std::endl;
#endif
            } else {

                ShapeElement extracted = element.extract(element.start, point_cur);
                element = element.extract(point_cur, element.end);
                if (extracted.start == extracted.end
                        && extracted.orientation != shape::ShapeElementOrientation::Full) {
                    continue;
                }

                if (extracted.type == shape::ShapeElementType::CircularArc
                        && extracted.contains((extracted.start + extracted.end) / 2)) {
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
                    std::cout << "change to line segment" << std::endl;
#endif
                    extracted.type = shape::ShapeElementType::LineSegment;
                }

                SplittedElement new_element;
                new_element.element = extracted;
                new_element.orig_shape_id = shape_pos;
                new_element.is_component_bridge = elements_info[element_pos].is_component_bridge;
                new_element.original_direction = true;
                output.components_splitted_elements[component_id].push_back(new_element);

#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
                std::cout << "  - " << point_cur.to_string() << std::endl;
                std::cout << "    " << output.components_splitted_elements[component_id].size() - 1 << " " << new_element.element.to_string() << std::endl;
                std::cout << "    length " << new_element.element.length() << std::endl;
#endif
            }
        }

        if (element.orientation == ShapeElementOrientation::Full
                || !equal(element.start, element.end)) {
            SplittedElement new_element;
            new_element.element = element;
            new_element.orig_shape_id = elements_info[element_pos].orig_shape_id;
            new_element.is_component_bridge = elements_info[element_pos].is_component_bridge;
            new_element.original_direction = true;
            output.components_splitted_elements[component_id].push_back(new_element);

#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
            std::cout << "  - " << output.components_splitted_elements[component_id].size() - 1 << " " << new_element.element.to_string() << std::endl;
            std::cout << "    length " << new_element.element.length() << std::endl;
#endif
        }
    }

    // Reverse some elements to help detecting duplicates.
    for (auto it = output.shape_component_ids.values_begin();
            it != output.shape_component_ids.values_end();
            ++it) {
        ComponentId component_id = *it;
        auto& splitted_elements = output.components_splitted_elements[component_id];
        for (SplittedElement& splitted_element: splitted_elements) {
            if (splitted_element.element.start.x < splitted_element.element.end.x)
                continue;
            if (splitted_element.element.start.x == splitted_element.element.end.x
                    && splitted_element.element.start.y < splitted_element.element.end.y) {
                continue;
            }
            splitted_element.element = splitted_element.element.reverse();
            splitted_element.original_direction = !splitted_element.original_direction;
        }
    }

    for (auto it = output.shape_component_ids.values_begin();
            it != output.shape_component_ids.values_end();
            ++it) {
        // Re-compute centers to avoid numerical issues.
        ComponentId component_id = *it;
        auto& splitted_elements = output.components_splitted_elements[component_id];
        for (SplittedElement& splitted_element: splitted_elements) {
            if (splitted_element.element.type == shape::ShapeElementType::CircularArc
                    && !(splitted_element.element.start == splitted_element.element.end)) {
                splitted_element.element.center = splitted_element.element.recompute_center();
            }
        }

        // Re-equalize points.
        std::vector<Point*> equalize_to_orig;
        std::vector<Point> equalize_input;
        for (ElementPos element_pos = 0;
                element_pos < (ElementPos)splitted_elements.size();
                ++element_pos) {
            ShapeElement& element = splitted_elements[element_pos].element;
            equalize_input.push_back(element.start);
            equalize_to_orig.push_back(&element.start);
            equalize_input.push_back(element.end);
            equalize_to_orig.push_back(&element.end);
            if (element.type == ShapeElementType::CircularArc) {
                equalize_input.push_back(element.center);
                equalize_to_orig.push_back(&element.center);
            }
        }
        std::vector<Point> equalize_output = equalize_points(equalize_input);
        for (ElementPos pos = 0; pos < (ElementPos)equalize_output.size(); ++pos)
            *equalize_to_orig[pos] = equalize_output[pos];

        // Re-recompute centers.
        for (SplittedElement& splitted_element: splitted_elements) {
            if (splitted_element.element.type == shape::ShapeElementType::CircularArc
                    && !(splitted_element.element.start == splitted_element.element.end)) {
                splitted_element.element.center = splitted_element.element.recompute_center();
            }
        }
    }

    // Remove duplicates in splitted elements.
    for (auto it = output.shape_component_ids.values_begin();
            it != output.shape_component_ids.values_end();
            ++it) {
        ComponentId component_id = *it;
        auto& splitted_elements = output.components_splitted_elements[component_id];
        std::sort(splitted_elements.begin(), splitted_elements.end());
        // Keep a single element for each group of identical elements. The
        // directions in which each shape goes through it are summed: the
        // element kept is from a shape for which this sum is not zero, in
        // the direction of this sum, so that the face on its left is inside
        // this shape. If there is no such shape, the element doesn't
        // separate the inside from the outside of any shape.
        std::vector<SplittedElement> unique_splitted_elements;
        for (ElementPos group_start = 0;
                group_start < (ElementPos)splitted_elements.size(); ) {
            ElementPos group_end = group_start + 1;
            while (group_end < (ElementPos)splitted_elements.size()
                    && splitted_elements[group_end] == splitted_elements[group_start]) {
                ++group_end;
            }
            SplittedElement splitted_element = splitted_elements[group_start];
            splitted_element.is_cancelled = true;
            for (ElementPos pos = group_start; pos < group_end; ++pos) {
                ShapePos orig_shape_id = splitted_elements[pos].orig_shape_id;
                Counter sum = 0;
                for (ElementPos pos_2 = group_start; pos_2 < group_end; ++pos_2) {
                    if (splitted_elements[pos_2].orig_shape_id != orig_shape_id)
                        continue;
                    sum += (splitted_elements[pos_2].original_direction)? 1: -1;
                }
                if (sum != 0) {
                    splitted_element = splitted_elements[pos];
                    splitted_element.original_direction = (sum > 0);
                    break;
                }
            }
            unique_splitted_elements.push_back(splitted_element);
            group_start = group_end;
        }
        splitted_elements = unique_splitted_elements;
    }

#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
    std::cout << "output.shape_component_ids.number_of_values() " << output.shape_component_ids.number_of_values() << std::endl;
    std::cout << "compute_splitted_elements end" << std::endl;
#endif
    return output;
}

using NodeId = int64_t;

struct BooleanOperationArc
{
    NodeId source_node_id = -1;

    NodeId end_node_id = -1;

    ElementPos reverse_arc_id = -1;
};

struct BooleanOperationNode
{
    std::vector<ElementPos> successors;
};

struct BooleanOperationGraph
{
    std::vector<BooleanOperationArc> arcs;

    std::vector<BooleanOperationNode> nodes;
};

BooleanOperationGraph compute_graph(
        std::vector<SplittedElement>& splitted_elements)
{
    // Sort all element points.
    //std::cout << "compute_graph splitted_elements.size() " << splitted_elements.size() << std::endl;
    std::vector<std::pair<ElementPos, bool>> sorted_element_points;
    for (ElementPos element_pos = 0;
            element_pos < (ElementPos)splitted_elements.size();
            ++element_pos) {
        sorted_element_points.push_back({element_pos, true});
        sorted_element_points.push_back({element_pos, false});
    }
    std::sort(
            sorted_element_points.begin(),
            sorted_element_points.end(),
            [&splitted_elements](
                const std::pair<ElementPos, bool>& p1,
                const std::pair<ElementPos, bool>& p2)
            {
                ElementPos element_pos_1 = p1.first;
                ElementPos element_pos_2 = p2.first;
                const ShapeElement& element_1 = splitted_elements[element_pos_1].element;
                const ShapeElement& element_2 = splitted_elements[element_pos_2].element;
                bool start_1 = p1.second;
                bool start_2 = p2.second;
                const Point& point_1 = (start_1)? element_1.start: element_1.end;
                const Point& point_2 = (start_2)? element_2.start: element_2.end;
                if (point_1.x != point_2.x)
                    return point_1.x < point_2.x;
                return point_1.y < point_2.y;
            });

    BooleanOperationGraph graph;
    graph.arcs = std::vector<BooleanOperationArc>(splitted_elements.size());
    // For each point associate a node id and build the graph arcs.
    Point point_prev = {0, 0};
    for (ElementPos pos = 0; pos < (ElementPos)sorted_element_points.size(); ++pos) {
        ElementPos element_pos = sorted_element_points[pos].first;
        const ShapeElement& element = splitted_elements[element_pos].element;
        bool start = sorted_element_points[pos].second;
        const Point& point = (start)? element.start: element.end;
        //std::cout << "pos " << pos
        //    << " element_pos " << element_pos
        //    << " start " << start
        //    << " point " << point.to_string()
        //    << std::endl;
        if (pos == 0 || !(point_prev == point))
            graph.nodes.push_back(BooleanOperationNode());
        NodeId node_id = graph.nodes.size() - 1;
        if (start) {
            graph.arcs[element_pos].source_node_id = node_id;
            graph.nodes[node_id].successors.push_back(element_pos);
        } else {
            graph.arcs[element_pos].end_node_id = node_id;
        }
        point_prev = point;
    }

    // Add reverse arcs.
    ElementPos initial_size = graph.arcs.size();
    for (ElementPos arc_id = 0; arc_id < initial_size; ++arc_id) {
        BooleanOperationArc& arc = graph.arcs[arc_id];
        const SplittedElement& splitted_element = splitted_elements[arc_id];
        ElementPos arc_reversed_id = graph.arcs.size();
        BooleanOperationArc arc_reversed;
        arc_reversed.source_node_id = arc.end_node_id;
        arc_reversed.end_node_id = arc.source_node_id;
        arc_reversed.reverse_arc_id = arc_id;
        arc.reverse_arc_id = arc_reversed_id;
        SplittedElement splitted_element_reversed;
        splitted_element_reversed.element = splitted_element.element.reverse();
        splitted_element_reversed.orig_shape_id = splitted_element.orig_shape_id;
        splitted_element_reversed.is_component_bridge = splitted_element.is_component_bridge;
        splitted_element_reversed.is_cancelled = splitted_element.is_cancelled;
        splitted_element_reversed.original_direction = !splitted_element.original_direction;
        splitted_elements.push_back(splitted_element_reversed);
        graph.arcs.push_back(arc_reversed);
        graph.nodes[arc_reversed.source_node_id].successors.push_back(arc_reversed_id);
    }

    //std::cout << "compute_graph end" << std::endl;
    return graph;
}

std::vector<ElementPos> compute_arcs_next(
        BooleanOperationGraph& graph,
        const std::vector<SplittedElement>& splitted_elements)
{
    std::vector<ElementPos> arcs_next(graph.arcs.size(), -1);
    for (NodeId node_id = 0; node_id < (NodeId)graph.nodes.size(); ++node_id) {
        BooleanOperationNode& node = graph.nodes[node_id];

        // Build the cycle of the arcs around this node, in anticlockwise
        // order.
        //
        // Consider a circle centered at the node. If each arc crosses it
        // exactly once, and the arcs don't intersect inside it, then the
        // points where they cross it are in the same cyclic order as the
        // arcs. The arcs don't intersect before their ends, otherwise they
        // would have been split at their intersection. A line segment
        // crosses the circle exactly once if its radius is smaller than its
        // length. A circular arc moves away from its start until the
        // antipode, then back towards its end, so it crosses the circle
        // exactly once if its radius is smaller than the distance between
        // its start and its end.
        //
        // The arcs are inserted one by one in the cycle, between the two
        // consecutive arcs which surround them. This is decided from the
        // angles between two arcs, each measured on the circle whose radius
        // is half the smallest safe radius of the two arcs. Using a circle
        // as large as possible matters: on a circle within the tolerance,
        // the numerical errors (e.g. on the recomputed center of an arc)
        // could decide the order of two tangent arcs instead of their
        // curvatures. So the radius isn't limited by the shortest arc of the
        // node, but only by the shortest of the two arcs compared.
        auto safe_radius = [&splitted_elements](ElementPos arc_id)
        {
            const ShapeElement& element = splitted_elements[arc_id].element;
            if (element.orientation == ShapeElementOrientation::Full)
                return element.radius();
            return distance(element.start, element.end);
        };
        // Vector from the node to the point where the arc crosses the circle
        // of radius 'radius' centered at the node.
        auto crossing_vector = [&splitted_elements](
                ElementPos arc_id,
                LengthDbl radius)
        {
            const ShapeElement& element = splitted_elements[arc_id].element;
            if (element.type == ShapeElementType::LineSegment)
                return radius * normalize(element.end - element.start);
            LengthDbl element_radius = element.radius();
            Angle angle = 2 * std::asin((std::min)(1.0, radius / (2 * element_radius)));
            if (element.orientation == ShapeElementOrientation::Clockwise)
                angle = -angle;
            return element.start.rotate_radians(element.center, angle) - element.start;
        };
        // Anticlockwise angle from 'vector_1' to 'vector_2', in [0, 2 pi).
        auto anticlockwise_angle = [](
                const Point& vector_1,
                const Point& vector_2)
        {
            Angle angle = std::atan2(
                    vector_1.x * vector_2.y - vector_1.y * vector_2.x,
                    vector_1.x * vector_2.x + vector_1.y * vector_2.y);
            if (angle < 0)
                angle += 2 * M_PI;
            return angle;
        };
        // Anticlockwise angle around the node from arc 'arc_1_id' to arc
        // 'arc_2_id', on the circle whose radius is half the smallest safe
        // radius of the two arcs.
        auto arcs_angle = [&safe_radius, &crossing_vector, &anticlockwise_angle](
                ElementPos arc_1_id,
                ElementPos arc_2_id)
        {
            LengthDbl radius = (std::min)(
                    safe_radius(arc_1_id),
                    safe_radius(arc_2_id)) / 2;
            return anticlockwise_angle(
                    crossing_vector(arc_1_id, radius),
                    crossing_vector(arc_2_id, radius));
        };
        // Whether, going anticlockwise around the node from arc 'arc_1_id',
        // arc 'arc_id' comes before arc 'arc_2_id'.
        //
        // Going anticlockwise from arc 1 to arc, then to arc 2, then back to
        // arc 1 makes one turn if arc is between arc 1 and arc 2, and two
        // turns otherwise. Only angles between two arcs are used, each on
        // the circle of its own pair of arcs: the decision doesn't depend on
        // the order of arc 1 and arc 2 on a smaller circle, which could be
        // within the tolerance because of a third, short arc.
        auto is_between = [&arcs_angle](
                ElementPos arc_1_id,
                ElementPos arc_id,
                ElementPos arc_2_id)
        {
            Angle angle = arcs_angle(arc_1_id, arc_id)
                + arcs_angle(arc_id, arc_2_id)
                + arcs_angle(arc_2_id, arc_1_id);
            return angle < 3 * M_PI;
        };
        std::vector<ElementPos> cycle;
        for (ElementPos arc_id: node.successors) {
            ElementPos insertion_pos = cycle.size();
            if (cycle.size() >= 2) {
                for (ElementPos pos = 0; pos < (ElementPos)cycle.size(); ++pos) {
                    ElementPos pos_next = (pos + 1) % cycle.size();
                    if (is_between(cycle[pos], arc_id, cycle[pos_next])) {
                        insertion_pos = pos + 1;
                        break;
                    }
                }
            }
            cycle.insert(cycle.begin() + insertion_pos, arc_id);
        }
        node.successors = cycle;
        // Update arcs_next.
        ElementPos arc_prev_id = node.successors.back();
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
        std::cout << "node_id " << node_id << std::endl;
#endif
        for (ElementPos arc_id: node.successors) {
            const BooleanOperationArc& arc = graph.arcs[arc_id];
            arcs_next[arc.reverse_arc_id] = arc_prev_id;
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
            const ShapeElement& element = splitted_elements[arc_id].element;
            std::cout << arc_id
                << " " << splitted_elements[arc_id].orig_shape_id
                << " " << element.to_string() << std::endl;
            std::cout << shape::to_string(angle_radian(element.tangent(element.start))) << std::endl;
#endif
            arc_prev_id = arc_id;
        }
    }
    return arcs_next;
}

ElementPos compute_start_element_pos(
        const std::vector<SplittedElement>& splitted_elements)
{
    // Find the rightmost point among all elements.
    Point p_max = {-std::numeric_limits<LengthDbl>::infinity(), -std::numeric_limits<LengthDbl>::infinity()};
    for (ElementPos element_pos = 0;
            element_pos < (ElementPos)splitted_elements.size();
            ++element_pos) {
        const SplittedElement& element = splitted_elements[element_pos];
        auto p = element.element.furthest_points(90);
        if (p.first.x > p_max.x
                || (p.first.x == p_max.x && p.first.y > p_max.y)) {
            p_max = p.first;
        }
        if (p.second.x > p_max.x
                || (p.second.x == p_max.x && p.second.y > p_max.y)) {
            p_max = p.second;
        }
    }
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
    std::cout << "p_max " << p_max.to_string() << std::endl;
#endif

    // Collect elements that pass through p_max.
    std::vector<ElementPos> rightest_elements_pos;
    for (ElementPos element_pos = 0;
            element_pos < (ElementPos)splitted_elements.size();
            ++element_pos) {
        const SplittedElement& element = splitted_elements[element_pos];
        if (element.element.contains(p_max))
            rightest_elements_pos.push_back(element_pos);
    }
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
    std::cout << "rightest_elements_pos.size() " << rightest_elements_pos.size() << std::endl;
#endif

    // Compute the step length used to sample a point slightly past p_max on
    // each candidate element.
    LengthDbl l = std::numeric_limits<LengthDbl>::infinity();
    for (ElementPos element_pos: rightest_elements_pos) {
        const SplittedElement& splitted_element = splitted_elements[element_pos];
        if (equal(p_max, splitted_element.element.end)
                && !equal(p_max, splitted_element.element.start))
            continue;
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
        std::cout << splitted_element.element.to_string() << std::endl;
#endif
        LengthDbl l0 = splitted_element.element.length(p_max);
        l = (std::min)(l, splitted_element.element.length() - l0);
    }
    l /= 2;
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
    std::cout << "l " << l << std::endl;
#endif

    // Among the candidates, pick the one whose direction from p_max is the
    // most counterclockwise (largest angle from the rightward direction).
    ElementPos element_start_pos = -1;
    Point largest_angle_point = p_max + Point{1, 0};
    for (ElementPos element_pos: rightest_elements_pos) {
        const SplittedElement& splitted_element = splitted_elements[element_pos];
        if (equal(p_max, splitted_element.element.end)
                && !equal(p_max, splitted_element.element.start))
            continue;
        LengthDbl l0 = splitted_element.element.length(p_max);
        Point point = splitted_element.element.point(l0 + l);
        if (strictly_lesser_angle(
                    largest_angle_point - p_max,
                    point - p_max)) {
            element_start_pos = element_pos;
            largest_angle_point = point;
        }
    }
    if (element_start_pos == -1) {
        throw std::logic_error(
                FUNC_SIGNATURE + ": element_start_pos is '-1'.");
    }
    return element_start_pos;
}

std::vector<ShapeWithHoles> compute_boolean_operation_component(
        const std::vector<ShapeWithHoles>& shapes,
        ComputeSplittedElementsOutput& cse_output,
        ComponentId component_id,
        BooleanOperation boolean_operation,
        ShapePos num_shapes_1 = 1,
        const std::vector<ShapePos>& group_ids = {},
        ShapePos num_groups = 0)
{
    //std::cout << "compute_boolean_operation_component" << std::endl;
    //for (const SplittedElement& splitted_element: splitted_elements)
    //    std::cout << splitted_element.element.to_string() << std::endl;
    //Writer().add_shapes_with_holes(shapes).write_json("compute_boolean_operation_component_input.json");

    std::vector<SplittedElement>& splitted_elements = cse_output.components_splitted_elements[component_id];
    std::vector<ShapeWithHoles> new_shapes;
    BooleanOperationGraph graph = compute_graph(splitted_elements);

#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
    Writer writer;
    for (const auto& splitted_element: splitted_elements)
        writer.add_element(splitted_element.element);
    writer.write_json("overlay.json");
#endif

    std::vector<ElementPos> arcs_next = compute_arcs_next(graph, splitted_elements);

    //if (boolean_operation == BooleanOperation::Difference) {
    //    std::vector<ShapeElement> elements;
    //    Writer writer;
    //    for (const auto& splitted_element: splitted_elements)
    //        writer.add_element(splitted_element.element);
    //    writer.write_json("overlay.json");
    //}

    std::vector<ShapeWithHoles> component_shapes;
    std::vector<ShapePos> component_group_ids;
    // For the difference and the symmetric difference, whether each shape of
    // the component is from the first operand.
    std::vector<uint8_t> component_is_shapes_1;
    for (auto it = cse_output.shape_component_ids.begin(component_id);
            it != cse_output.shape_component_ids.end(component_id);
            ++it) {
        component_shapes.push_back(shapes[*it]);
        component_group_ids.push_back(group_ids.empty()? *it: group_ids[*it]);
        component_is_shapes_1.push_back(*it < num_shapes_1);
    }
    ShapePos component_num_groups = group_ids.empty()? (ShapePos)shapes.size(): num_groups;
    IntersectionTree intersection_tree(component_shapes, {}, {});

    // Find an element from the outline.
    // To do so, we look at the rightmost node of the graph.
    ElementPos element_start_pos = compute_start_element_pos(splitted_elements);
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
    std::cout << "element_start_pos " << element_start_pos << std::endl
        << "    " << splitted_elements[element_start_pos].element.to_string() << std::endl;
#endif

    // Find outer loop.
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
    std::cout << "find outer loop..." << std::endl;
#endif
    std::vector<uint8_t> element_is_processed(splitted_elements.size(), 0);
    ElementPos element_cur_pos = element_start_pos;
    Shape outline;
    while (!element_is_processed[element_cur_pos]) {
        const ShapeElement& element_cur = splitted_elements[element_cur_pos].element;
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
        std::cout << "element_cur " << element_cur_pos
            << " " << element_cur.to_string() << std::endl;
#endif
        element_is_processed[element_cur_pos] = 1;
        outline.elements.push_back(element_cur);
        if (element_cur.orientation == ShapeElementOrientation::Full)
            break;
        element_cur_pos = arcs_next[element_cur_pos];
    }

    //std::cout << "shape " << outline.to_string(0) << std::endl;
    switch (boolean_operation) {
    case BooleanOperation::Union: {
        ShapeWithHoles new_shape;
        new_shape.shape = outline.reverse();
        new_shape.shape = remove_redundant_vertices(new_shape.shape).second;
        new_shape.shape = remove_aligned_vertices(new_shape.shape).second;

        // Check if the face is valid.
        if (strictly_lesser(new_shape.shape.compute_area(), 0.0)) {
            throw std::logic_error(
                    FUNC_SIGNATURE + ": "
                    "outline area is not positive.");
        }

        new_shapes.push_back(new_shape);
        break;
    } case BooleanOperation::Intersection: {
        break;
    } case BooleanOperation::Difference: {
        break;
    } case BooleanOperation::SymmetricDifference: {
        break;
    } case BooleanOperation::OutlineExtraction: {
        ShapeWithHoles new_shape;
        new_shape.shape = outline.reverse();
        new_shape.shape = remove_redundant_vertices(new_shape.shape).second;
        new_shape.shape = remove_aligned_vertices(new_shape.shape).second;

        // Check if the face is valid.
        if (strictly_lesser(new_shape.shape.compute_area(), 0.0)) {
            throw std::logic_error(
                    FUNC_SIGNATURE + ": "
                    "outline area is not positive.");
        }

        new_shapes.push_back(new_shape);
        return new_shapes;
        break;
    } case BooleanOperation::FaceExtraction: {
        break;
    }
    }

    // Process each face.
    element_start_pos = -1;
    for (;;) {
        // Find an unprocessed element.
        element_start_pos = -1;
        for (ElementPos element_pos = element_start_pos + 1;
                element_pos < (ElementPos)splitted_elements.size();
                ++element_pos) {
            const BooleanOperationArc& arc = graph.arcs[element_pos];
            const ShapeElement& element = splitted_elements[element_pos].element;
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
            std::cout << "element " << element_pos
                << " " << element.to_string()
                << " proc " << element_is_processed[element_pos]
                << std::endl;
#endif
            if (!element_is_processed[element_pos]) {
                element_start_pos = element_pos;
                break;
            }
        }
        // If all elements have already been processed, stop.
        if (element_start_pos == -1)
            break;

#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
        std::cout << "find faces..." << std::endl;
#endif
        Shape face;
        std::vector<uint8_t> is_inside(component_shapes.size(), 0);
        ElementPos element_cur_pos = element_start_pos;
        while (!element_is_processed[element_cur_pos]) {
            const SplittedElement& splitted_element_cur = splitted_elements[element_cur_pos];
            const ShapeElement& element_cur = splitted_element_cur.element;
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
            std::cout << "element_cur " << element_cur_pos
                << " " << element_cur.to_string() << std::endl;
#endif
            face.elements.push_back(element_cur);
            element_is_processed[element_cur_pos] = 1;
            if (splitted_element_cur.original_direction
                    && !splitted_element_cur.is_component_bridge
                    && !splitted_element_cur.is_cancelled) {
                ShapePos pos = cse_output.shape_component_ids.position(splitted_element_cur.orig_shape_id);
                is_inside[pos] = 1;
            }
            if (element_cur.orientation == ShapeElementOrientation::Full)
                break;
            element_cur_pos = arcs_next[element_cur_pos];
        }

        //std::cout << "face finished size " << face.elements.size() << std::endl;
        //std::cout << face.to_string(0) << std::endl;

        // Check if the face is valid.
        if (!equal(face.elements.back().end, face.elements.front().start)) {
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
            std::cout << face.to_string(0) << std::endl;
#endif
            throw std::logic_error(
                    FUNC_SIGNATURE + ": "
                    "face is not closed.");
        }

        // Check if the face is valid.
        if (strictly_lesser(face.compute_area(), 0.0)) {
#ifdef BOOLEAN_OPERATIONS_ENABLE_DEBUG
            std::cout << face.to_string(0) << std::endl;
            Writer()
                .add_shape(face, "Face")
                .add_shapes_with_holes(shapes, "Shape")
                .write_json("face.json");
#endif
            throw std::logic_error(
                    FUNC_SIGNATURE + ": "
                    "face area is not positive; "
                    "area: " + std::to_string(face.compute_area()) + ".");
        }

        switch (boolean_operation) {
        case BooleanOperation::Union: {
            // Fast check.
            bool ok = false;
            for (ShapePos shape_pos = 0;
                    shape_pos < (ShapePos)component_shapes.size();
                    ++shape_pos) {
                if (is_inside[shape_pos]) {
                    ok = true;
                    break;
                }
            }
            //std::cout << "ok " << ok << std::endl;
            if (ok)
                break;

            // Fix backtracks caused by numerical issues.
            face = remove_backtracks(face);

            // Real check.
            IntersectionTree::IntersectOutput intersection_output = intersection_tree.intersect(
                    face.find_point_strictly_inside(),
                    false);
            //std::cout << "intersection_output.shape_ids.size() " << intersection_output.shape_ids.size() << std::endl;
            if (intersection_output.shape_ids.empty()) {
                //std::cout << "add hole" << std::endl;
                face = remove_redundant_vertices(face).second;
                face = remove_aligned_vertices(face).second;
                new_shapes[0].holes.push_back(face);
            }

            break;
        } case BooleanOperation::Intersection: {
            // Fast check: the face must be inside at least one shape of
            // every group.
            std::vector<uint8_t> is_inside_group(component_num_groups, 0);
            for (ShapePos shape_pos = 0;
                    shape_pos < (ShapePos)component_shapes.size();
                    ++shape_pos) {
                if (is_inside[shape_pos])
                    is_inside_group[component_group_ids[shape_pos]] = 1;
            }
            bool ok = true;
            for (ShapePos group_pos = 0;
                    group_pos < component_num_groups;
                    ++group_pos) {
                if (!is_inside_group[group_pos]) {
                    ok = false;
                    break;
                }
            }
            //std::cout << "ok " << ok << std::endl;
            if (ok) {
                face = remove_redundant_vertices(face).second;
                face = remove_aligned_vertices(face).second;
                new_shapes.push_back({face});
                break;
            }

            // Real check.
            IntersectionTree::IntersectOutput intersection_output = intersection_tree.intersect(
                    face.find_point_strictly_inside(),
                    false);
            std::vector<uint8_t> real_inside_group(component_num_groups, 0);
            for (ShapePos shape_pos: intersection_output.shape_ids)
                real_inside_group[component_group_ids[shape_pos]] = 1;
            bool real_ok = true;
            for (ShapePos group_pos = 0;
                    group_pos < component_num_groups;
                    ++group_pos) {
                if (!real_inside_group[group_pos]) {
                    real_ok = false;
                    break;
                }
            }
            if (real_ok) {
                //std::cout << "add face" << std::endl;
                face = remove_redundant_vertices(face).second;
                face = remove_aligned_vertices(face).second;
                new_shapes.push_back({face});
            }

            break;
        } case BooleanOperation::Difference: {
            // Fast check: disqualify if inside any shape from shapes_2.
            bool ok = true;
            for (ShapePos shape_pos = 0;
                    shape_pos < (ShapePos)component_shapes.size();
                    ++shape_pos) {
                if (component_is_shapes_1[shape_pos])
                    continue;
                if (is_inside[shape_pos]) {
                    ok = false;
                    break;
                }
            }
            //std::cout << "ok " << ok << std::endl;
            if (!ok)
                break;

            //std::cout << face.find_point_strictly_inside().to_string() << std::endl;

            // Real check: keep if inside at least one shape from shapes_1
            // and not inside any shape from shapes_2.
            IntersectionTree::IntersectOutput intersection_output = intersection_tree.intersect(
                    face.find_point_strictly_inside(),
                    false);
            //std::cout << "intersection_output.shape_ids.size() " << intersection_output.shape_ids.size() << std::endl;
            bool inside_shapes_1 = false;
            bool inside_shapes_2 = false;
            for (ShapePos shape_pos: intersection_output.shape_ids) {
                if (component_is_shapes_1[shape_pos]) inside_shapes_1 = true;
                else inside_shapes_2 = true;
            }
            if (inside_shapes_1 && !inside_shapes_2) {
                //std::cout << "add face" << std::endl;
                face = remove_redundant_vertices(face).second;
                face = remove_aligned_vertices(face).second;
                new_shapes.push_back({face});
            }

            break;
        } case BooleanOperation::SymmetricDifference: {
            // Fast check: discard if inside at least one shape from each side.
            bool fast_inside_1 = false;
            bool fast_inside_2 = false;
            for (ShapePos shape_pos = 0;
                    shape_pos < (ShapePos)component_shapes.size();
                    ++shape_pos) {
                if (!is_inside[shape_pos])
                    continue;
                if (component_is_shapes_1[shape_pos]) fast_inside_1 = true;
                else fast_inside_2 = true;
            }
            if (fast_inside_1 && fast_inside_2)
                break;

            // Real check: keep if inside exactly one side (XOR).
            IntersectionTree::IntersectOutput intersection_output = intersection_tree.intersect(
                    face.find_point_strictly_inside(),
                    false);
            bool inside_shapes_1 = false;
            bool inside_shapes_2 = false;
            for (ShapePos shape_pos: intersection_output.shape_ids) {
                if (component_is_shapes_1[shape_pos]) inside_shapes_1 = true;
                else inside_shapes_2 = true;
            }
            if (inside_shapes_1 != inside_shapes_2) {
                face = remove_redundant_vertices(face).second;
                face = remove_aligned_vertices(face).second;
                new_shapes.push_back({face});
            }

            break;
        } case BooleanOperation::OutlineExtraction: {
            throw std::logic_error(FUNC_SIGNATURE);
            break;
        } case BooleanOperation::FaceExtraction: {
            face = remove_redundant_vertices(face).second;
            face = remove_aligned_vertices(face).second;
            if (face.compute_area() > 0)
                new_shapes.push_back({face});
            break;
        }
        }
    }

    if (boolean_operation == BooleanOperation::Union)
        new_shapes = fix_self_intersections(new_shapes[0]).shapes_with_holes;

    return new_shapes;
}

std::vector<ShapeWithHoles> compute_boolean_operation(
        const std::vector<ShapeWithHoles>& shapes,
        BooleanOperation boolean_operation,
        ShapePos num_shapes_1 = 1,
        const std::vector<ShapePos>& group_ids = {})
{
    //std::cout << "compute_boolean_operation " << (int)boolean_operation << " shapes.size() " << shapes.size() << std::endl;
    //if (boolean_operation == BooleanOperation::Difference)
    //    write_json(shapes, {}, "boolean_operation_input.json");
    //for (const ShapeWithHoles& shape: shapes)
    //    std::cout << shape.to_string(2) << std::endl;

    std::vector<ShapeWithHoles> output;

    for (ShapePos shape_pos = 0;
            shape_pos < (ShapePos)shapes.size();
            ++shape_pos) {
        const ShapeWithHoles& shape = shapes[shape_pos];
        if (shape.shape.elements.empty())
            throw std::invalid_argument(FUNC_SIGNATURE);
        for (const Shape& hole: shape.holes)
            if (hole.elements.empty())
                throw std::invalid_argument(FUNC_SIGNATURE);
    }

    // Union
    // - outline
    // - faces that are in no shapes as holes
    // Intersection
    // - no outline
    // - faces that are in all shapes are shapes
    // - holes?
    // Difference
    // - no outline
    // - faces that are in the first shape and not in other shapes are shapes
    // Symmetric difference
    // - no outline
    // - faces that are in exactly a single shape are shapes

    // Compute intersections and update the connected component of each input
    // shape.
    ComputeSplittedElementsOutput cse_output = compute_splitted_elements(shapes, boolean_operation);

    // Number of groups for the Intersection operation: with no explicit
    // grouping, each shape is its own group (identical to the previous,
    // non-grouped behavior).
    ShapePos num_groups = (ShapePos)shapes.size();
    if (!group_ids.empty()) {
        num_groups = 0;
        for (ShapePos group_id: group_ids)
            if (group_id + 1 > num_groups)
                num_groups = group_id + 1;
    }

    // For each connected component.
    for (ComponentId component_id = 0;
            component_id < (ShapePos)shapes.size();
            ++component_id) {
        if (cse_output.shape_component_ids.number_of_elements(component_id) == 0)
            continue;
        if (boolean_operation == BooleanOperation::Difference) {
            bool contains_shapes_1 = false;
            for (ShapePos shape_1_pos = 0;
                    shape_1_pos < num_shapes_1;
                    ++shape_1_pos) {
                if (cse_output.shape_component_ids[shape_1_pos] == component_id) {
                    contains_shapes_1 = true;
                    break;
                }
            }
            if (!contains_shapes_1)
                continue;
        }
        if (boolean_operation == BooleanOperation::Intersection) {
            // Skip this component unless it contains at least one shape
            // from every group; otherwise no face of this component can be
            // inside every group.
            std::vector<uint8_t> component_has_group(num_groups, 0);
            for (auto it = cse_output.shape_component_ids.begin(component_id);
                    it != cse_output.shape_component_ids.end(component_id);
                    ++it) {
                ShapePos group_id = group_ids.empty()? *it: group_ids[*it];
                component_has_group[group_id] = 1;
            }
            bool contains_all_groups = true;
            for (ShapePos group_id = 0; group_id < num_groups; ++group_id) {
                if (!component_has_group[group_id]) {
                    contains_all_groups = false;
                    break;
                }
            }
            if (!contains_all_groups)
                continue;
        }
        // Compute the union of the shapes from this component.
        //std::cout << "component_id " << component_id
        //    << " " << cse_output.shape_component_ids.number_of_elements(component_id)
        //    << std::endl;
        std::vector<ShapeWithHoles> new_shapes = compute_boolean_operation_component(
                shapes,
                cse_output,
                component_id,
                boolean_operation,
                num_shapes_1,
                group_ids,
                num_groups);
        for (const ShapeWithHoles& new_shape: new_shapes)
            output.push_back(new_shape);
    }

    //write_json(output, {}, "output.json");
    return output;
}

}

MultiShapeWithHoles shape::compute_union(
        const std::vector<ShapeWithHoles>& shapes)
{
    //std::cout << "compute_union " << shapes.size() << std::endl;
    //compute_union_export_inputs(
    //        "compute_union_inputs.json",
    //        shapes);

    return {compute_boolean_operation(
            shapes,
            BooleanOperation::Union)};
}

void shape::compute_union_export_inputs(
        const std::string& file_path,
        const std::vector<ShapeWithHoles>& shapes)
{
    std::ofstream file{file_path};
    nlohmann::json json;
    for (ShapePos shape_pos = 0;
            shape_pos < (ShapePos)shapes.size();
            ++shape_pos) {
        json["shapes"][shape_pos] = shapes[shape_pos].to_json();
    }
    file << std::setw(4) << json << std::endl;
}

MultiShapeWithHoles shape::compute_intersection(
        const std::vector<ShapeWithHoles>& shapes)
{
    std::vector<ShapeWithHoles> faces = compute_boolean_operation(
            shapes,
            BooleanOperation::Intersection);
    return compute_union(faces);
}

void shape::compute_intersection_export_inputs(
        const std::string& file_path,
        const std::vector<ShapeWithHoles>& shapes)
{
    std::ofstream file{file_path};
    nlohmann::json json;
    for (ShapePos shape_pos = 0;
            shape_pos < (ShapePos)shapes.size();
            ++shape_pos) {
        json["shapes"][shape_pos] = shapes[shape_pos].to_json();
    }
    file << std::setw(4) << json << std::endl;
}

std::vector<ShapeWithHoles> shape::compute_intersection_faces(
        const std::vector<MultiShapeWithHoles>& multi_shapes)
{
    // An empty multi-shape represents an empty region: intersecting with it
    // always yields an empty result.
    for (const MultiShapeWithHoles& multi_shape: multi_shapes)
        if (multi_shape.shapes_with_holes.empty())
            return {};

    std::vector<ShapeWithHoles> shapes;
    std::vector<ShapePos> group_ids;
    for (ShapePos group_id = 0;
            group_id < (ShapePos)multi_shapes.size();
            ++group_id) {
        for (const ShapeWithHoles& shape: multi_shapes[group_id].shapes_with_holes) {
            shapes.push_back(shape);
            group_ids.push_back(group_id);
        }
    }

    return compute_boolean_operation(
            shapes,
            BooleanOperation::Intersection,
            1,
            group_ids);
}

MultiShapeWithHoles shape::compute_intersection(
        const std::vector<MultiShapeWithHoles>& multi_shapes)
{
    return compute_union(compute_intersection_faces(multi_shapes));
}

MultiShapeWithHoles shape::compute_intersection(
        const ShapeWithHoles& shape_1,
        const ShapeWithHoles& shape_2)
{
    return compute_intersection(std::vector<ShapeWithHoles>{shape_1, shape_2});
}

MultiShapeWithHoles shape::compute_difference(
        const MultiShapeWithHoles& shapes_1,
        const MultiShapeWithHoles& shapes_2)
{
    std::vector<ShapeWithHoles> v = shapes_1.shapes_with_holes;
    v.insert(v.end(), shapes_2.shapes_with_holes.begin(), shapes_2.shapes_with_holes.end());
    std::vector<ShapeWithHoles> faces = compute_boolean_operation(
            v,
            BooleanOperation::Difference,
            shapes_1.shapes_with_holes.size());
    return compute_union(faces);
}

MultiShapeWithHoles shape::compute_difference(
        const ShapeWithHoles& shape_1,
        const ShapeWithHoles& shape_2)
{
    return compute_difference(
            MultiShapeWithHoles{{shape_1}},
            MultiShapeWithHoles{{shape_2}});
}

MultiShapeWithHoles shape::compute_symmetric_difference(
        const MultiShapeWithHoles& shapes_1,
        const MultiShapeWithHoles& shapes_2)
{
    std::vector<ShapeWithHoles> v = shapes_1.shapes_with_holes;
    v.insert(v.end(), shapes_2.shapes_with_holes.begin(), shapes_2.shapes_with_holes.end());
    std::vector<ShapeWithHoles> faces = compute_boolean_operation(
            v,
            BooleanOperation::SymmetricDifference,
            shapes_1.shapes_with_holes.size());
    return compute_union(faces);
}

MultiShapeWithHoles shape::compute_symmetric_difference(
        const ShapeWithHoles& shape_1,
        const ShapeWithHoles& shape_2)
{
    return compute_symmetric_difference(
            MultiShapeWithHoles{{shape_1}},
            MultiShapeWithHoles{{shape_2}});
}

Shape shape::extract_outline(
        const Shape& shape)
{
    auto output = compute_boolean_operation(
            {{shape}},
            BooleanOperation::OutlineExtraction);
    return output.front().shape;
}

std::vector<Shape> shape::extract_faces(
        const Shape& shape)
{
    auto output = compute_boolean_operation(
            {{shape}},
            BooleanOperation::FaceExtraction);
    std::vector<Shape> faces;
    for (const ShapeWithHoles& shape: output)
        faces.push_back(shape.shape);
    return faces;
}

struct HoleGraph
{
    std::vector<std::vector<ShapePos>> components;
    ShapePos outline_component = -1;
    std::vector<ShapePos> holes_components;
};

HoleGraph compute_hole_graph(
        const ShapeWithHoles& shape)
{
    std::vector<ShapeWithHoles> intersection_tree_shapes;
    for (const Shape& hole: shape.holes)
        intersection_tree_shapes.push_back({hole});
    IntersectionTree intersection_tree({intersection_tree_shapes}, {}, {});
    std::vector<std::pair<ShapePos, ShapePos>> touching_shapes
        = intersection_tree.compute_intersecting_shapes(false);

    // Identify connected holes.
    std::vector<std::vector<ShapePos>> graph(shape.holes.size() + 1);
    for (auto p: touching_shapes) {
        //std::cout << "edge " << p.first << " " << p.second << std::endl;
        graph[p.first].push_back(p.second);
        graph[p.second].push_back(p.first);
    }

    IntersectionTree intersection_tree_2({}, {shape.shape.elements}, {});
    for (ShapePos hole_pos = 0;
            hole_pos < (ShapePos)shape.holes.size();
            ++hole_pos) {
        const Shape& hole = shape.holes[hole_pos];
        IntersectionTree::IntersectOutput intersections = intersection_tree_2.intersect(hole, false);
        if (intersections.element_ids.empty())
            continue;
        graph[shape.holes.size()].push_back(hole_pos);
        graph[hole_pos].push_back(shape.holes.size());
    }

    // Find connected components.
    HoleGraph output;
    output.holes_components = std::vector<ShapePos>(shape.holes.size() + 1, -1);
    ShapePos hole_pos = 0;
    for (;;) {
        while (hole_pos <= shape.holes.size()
                && output.holes_components[hole_pos] != -1) {
            hole_pos++;
        }
        if (hole_pos == shape.holes.size() + 1)
            break;

        ShapePos component_id = output.components.size();
        std::vector<ShapePos> component;
        bool component_contains_outline = false;
        if (hole_pos == shape.holes.size())
            component_contains_outline = true;
        output.holes_components[hole_pos] = component_id;
        //std::cout << "hole_pos " << hole_pos << std::endl;
        component.push_back(hole_pos);
        std::vector<ShapePos> stack = {hole_pos};
        while (!stack.empty()) {
            ShapePos shape_cur_pos = stack.back();
            stack.pop_back();
            for (ShapePos neighbor: graph[shape_cur_pos]) {
                if (output.holes_components[neighbor] != -1)
                    continue;
                if (neighbor == shape.holes.size())
                    component_contains_outline = true;
                stack.push_back(neighbor);
                //std::cout << "neighbor " << neighbor << std::endl;
                output.holes_components[neighbor] = component_id;
                component.push_back(neighbor);
            }
        }

        output.components.push_back(component);
        if (component_contains_outline)
            output.outline_component = component_id;
    }

    return output;
}

std::vector<ShapeElement> shape::find_holes_bridges(
        const ShapeWithHoles& shape)
{
    if (shape.holes.empty())
        return {};
    HoleGraph hole_graph = compute_hole_graph(shape);

    std::vector<ShapeElement> bridges;
    AxisAlignedBoundingBox aabb = shape.compute_min_max();
    for (ShapePos component_id = 0;
            component_id < (ShapePos)hole_graph.components.size();
            ++component_id) {
        //std::cout << "component_id " << component_id
        //    << " / " << components.size() << std::endl;
        if (component_id == hole_graph.outline_component)
            continue;
        const std::vector<ShapePos>& component = hole_graph.components[component_id];

        // Find the left-most point of the component.
        Point end = {aabb.x_max + 1, 0};
        for (ShapePos hole_pos: component) {
            //std::cout << "hole_pos " << hole_pos << std::endl;
            const Shape& hole = shape.holes[hole_pos];
            auto furthest_points = hole.compute_furthest_points(90);
            if (strictly_greater(end.x, furthest_points.second.point.x))
                end = furthest_points.second.point;
        }

        ShapeElement ray;
        ray.type = ShapeElementType::LineSegment;
        ray.start.x = aabb.x_min;
        ray.start.y = end.y;
        ray.end.x = end.x;
        ray.end.y = end.y;

        LengthDbl x_max = -std::numeric_limits<LengthDbl>::infinity();
        for (ShapePos shape_pos = 0;
                shape_pos <= (ShapePos)shape.holes.size();
                ++shape_pos) {
            if (shape_pos != (ShapePos)shape.holes.size() && hole_graph.holes_components[shape_pos] == component_id)
                continue;
            const Shape& current_shape = (shape_pos == (ShapePos)shape.holes.size())? shape.shape: shape.holes[shape_pos];
            for (ElementPos element_pos = 0;
                    element_pos < (ElementPos)current_shape.elements.size();
                    ++element_pos) {
                const ShapeElement& element = current_shape.elements[element_pos];
                ShapeElementIntersectionsOutput intersections = compute_intersections(ray, element);
                for (const ShapeElement& overlapping_part: intersections.overlapping_parts) {
                    auto x = overlapping_part.min_max().x_max;
                    if (strictly_greater(x, end.x))
                        continue;
                    if (strictly_lesser(x_max, x))
                        x_max = x;
                }
                for (const Point& intersection: intersections.improper_intersections) {
                    if (strictly_greater(intersection.x, end.x))
                        continue;
                    if (strictly_lesser(x_max, intersection.x))
                        x_max = intersection.x;
                }
                for (const Point& intersection: intersections.proper_intersections) {
                    if (strictly_greater(intersection.x, end.x))
                        continue;
                    if (strictly_lesser(x_max, intersection.x))
                        x_max = intersection.x;
                }
            }
        }

        // If the ray hit nothing, this hole component isn't actually inside
        // the outer boundary / the rest of the shape (e.g. a hole not fully
        // nested in its outer shape) -- fail loudly here instead of silently
        // building a bridge element with an infinite coordinate, which would
        // only surface much later as a confusing, unrelated-looking failure
        // deep in the boolean-operations face-tracing code.
        if (!std::isfinite(x_max)) {
            throw std::invalid_argument(
                    FUNC_SIGNATURE + ": "
                    "no bridge found for hole component " + std::to_string(component_id) + "; "
                    "the hole is likely not (fully) contained in the outer shape.");
        }

        bridges.push_back(build_line_segment({x_max, end.y}, end));
    }
    return bridges;
}

MultiShapeWithHoles shape::bridge_touching_holes(
        const ShapeWithHoles& shape)
{
    HoleGraph hole_graph = compute_hole_graph(shape);

    std::vector<ShapeWithHoles> v;
    v.push_back({shape.shape});
    for (ShapePos hole_pos: hole_graph.components[hole_graph.outline_component]) {
        if (hole_pos == shape.holes.size())
            continue;
        v.push_back({shape.holes[hole_pos]});
    }
    std::vector<ShapeWithHoles> faces = compute_boolean_operation(
            v,
            BooleanOperation::Difference);
    MultiShapeWithHoles output;
    for (const ShapeWithHoles& face: faces) {
        ShapeWithHoles shape_with_holes = face;
        for (ShapePos hole_pos = 0;
                hole_pos < (ShapePos)shape.holes.size();
                ++hole_pos) {
            if (hole_graph.holes_components[hole_pos] == hole_graph.outline_component)
                continue;
            const Shape& hole = shape.holes[hole_pos];
            if (face.contains(hole.find_point_strictly_inside(), true))
                shape_with_holes.holes.push_back(hole);
        }
        output.shapes_with_holes.push_back(shape_with_holes);
    }
    return output;
}
