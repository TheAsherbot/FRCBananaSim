/**
 * @file Scene.h
 * @brief Central ECS world context managing entities, component pools, and systems.
 */

#pragma once

#include <vector>
#include <tuple>
#include <memory>
#include <limits>
#include <utility>

#include "Entity.h"
#include "IComponentStorage.h"
#include "ComponentStorage.h"

namespace FRCBananaSim::Core::ECS::Core
{
    namespace detail
    {
        std::size_t NextComponentTypeId() noexcept;

        template<typename T>
        inline std::size_t ComponentTypeId() noexcept
        {
            static const std::size_t id = NextComponentTypeId();
            return id;
        }
    }

    class ISystem;

    /**
     * @class Scene
     * @brief The ECS world container owning all entities, components, and systems.
     */
    class Scene
    {
    public:
        /**
         * @brief Constructs an empty scene with no entities or systems.
         */
        Scene();

        /**
         * @brief Destructor. Defined out-of-line in Scene.cpp to allow forward declaration of ISystem.
         */
        ~Scene();

        /**
         * @brief Creates a new unique Entity in the scene, recycling dead IDs when available.
         * @return The newly assigned Entity handle.
         */
        Entity CreateEntity();

        /**
         * @brief Destroys an entity in O(1) via swap-and-pop, removes all its components, and updates hierarchy links.
         * @param entity The entity handle to destroy.
         */
        void DestroyEntity(Entity entity);

        /**
         * @brief Destroys all active entities, cleans up all components, and empties all systems.
         */
        void Clear();

        /**
         * @brief Retrieves the list of all currently active entities.
         * @return Const reference to the active entity vector.
         */
        const std::vector<Entity>& GetEntities() const;

        /**
         * @brief Checks if an entity handle is currently valid and active in the scene.
         * @param entity The entity handle to inspect.
         * @return True if valid and alive, false otherwise.
         */
        bool IsEntityValid(Entity entity) const
        {
            return entity < entityToIndex.size() && entityToIndex[entity] != invalidIndex;
        }

        bool IsAlive(Entity entity) const { return IsEntityValid(entity); }
        /** Generation increments each time an ID is destroyed/recycled. */
        std::uint32_t GetEntityGeneration(Entity entity) const
        {
            return entity < entityGenerations.size() ? entityGenerations[entity] : 0;
        }

        /**
         * @brief Checks if an entity possesses a component of type T.
         * @tparam T The component type to check.
         * @param entity The entity handle to inspect.
         * @return True if the component exists on the entity, false otherwise.
         */
        template<typename T>
        bool HasComponent(Entity entity) const;

        /**
         * @brief Retrieves a mutable pointer to an entity's component of type T.
         * @tparam T The component type to retrieve.
         * @param entity The entity handle.
         * @return Pointer to the component if found; nullptr otherwise.
         */
        template<typename T>
        T* GetComponent(Entity entity);

        /**
         * @brief Retrieves a read-only const pointer to an entity's component of type T.
         * @tparam T The component type to retrieve.
         * @param entity The entity handle.
         * @return Const pointer to the component if found; nullptr otherwise.
         */
        template<typename T>
        const T* GetComponent(Entity entity) const;

        template<typename T>
        std::size_t GetComponentCount() const;

        /**
         * @brief Adds or replaces a component of type T on an entity.
         * @tparam T The component type.
         * @param entity The entity handle.
         * @param component The component instance to assign.
         */
        template<typename T>
        void AddComponent(Entity entity, const T& component);

        /**
         * @brief Removes a component of type T from an entity if present.
         * @tparam T The component type to remove.
         * @param entity The entity handle.
         */
        template<typename T>
        void RemoveComponent(Entity entity);

        /**
         * @brief Queries all entities possessing all requested component types.
         * @note Resolves all storage pointers once upfront and short-circuits if any
         *       requested storage does not exist. Iteration order is driven by the FIRST
         *       type specified in Ts... For optimal performance, specify the rarest
         *       component type first.
         * @tparam Ts List of component types that matching entities must have.
         * @return Vector of entities matching all component requirements.
         */
        template<typename... Ts>
        std::vector<Entity> Query() const;

        /**
         * @brief Populates an existing vector with entities matching Ts..., reusing its heap capacity.
         */
        template<typename... Ts>
        void QueryInto(std::vector<Entity>& out) const;

        /**
         * @brief Iterates over all entities possessing all requested component types without allocating a vector.
         * @tparam First The primary component type whose dense array drives iteration (specify the rarest component first).
         * @tparam Rest Additional required component types.
         * @tparam Func Invocable with signature void(Entity, First&, Rest&...).
         * @param func Callback executed for each matching entity.
         */
        template<typename First, typename... Rest, typename Func>
        void Each(Func&& func);

        /** @brief Const overload of Scene::Each for read-only iteration. */
        template<typename First, typename... Rest, typename Func>
        void Each(Func&& func) const;

        /**
         * @brief Adds and transfers ownership of an ISystem to the scene.
         * @param system Unique pointer to the system instance.
         */
        void AddSystem(std::unique_ptr<ISystem> system);

        /**
         * @brief Sets the current frame delta time in seconds.
         * @param dt Frame delta time in seconds.
         */
        void SetDeltaTime(double dt);

        /**
         * @brief Sets the fixed physics delta time in seconds.
         * @param dt Fixed delta time in seconds.
         */
        void SetFixedDeltaTime(double dt);

        /**
         * @brief Gets the current frame delta time in seconds.
         * @return Frame delta time in seconds.
         */
        double GetDeltaTime() const;

        /**
         * @brief Gets the fixed physics delta time in seconds.
         * @return Fixed physics delta time in seconds.
         */
        double GetFixedDeltaTime() const;

        /**
         * @brief Executes the Update() hook across all registered systems.
         */
        void UpdateSystems();

        /**
         * @brief Executes the FixedUpdate() hook across all registered systems.
         */
        void FixedUpdateSystems();

        /**
         * @brief Executes the RenderUpdate() hook across all registered systems.
         */
        void RenderUpdateSystems();

        /**
         * @brief Sets or updates the parent-child relationship between two entities.
         * @param child The child entity handle.
         * @param parent The parent entity handle (or invalidEntity to detach).
         */
        void SetParent(Entity child, Entity parent);

    private:
        static constexpr std::size_t invalidIndex = (std::numeric_limits<std::size_t>::max)();

        Entity nextEntity{ 1 };
        std::vector<Entity> entities;
        std::vector<Entity> freeEntities;
        std::vector<std::size_t> entityToIndex;
        std::vector<std::uint32_t> entityGenerations;

        double deltaTime{ 0.0 };
        double fixedDeltaTime{ 0.0 };

        std::vector<std::unique_ptr<IComponentStorage>> storages;
        std::vector<std::unique_ptr<ISystem>> systems;

        template<typename T>
        ComponentStorage<T>* GetStorage();

        template<typename T>
        const ComponentStorage<T>* GetStorageConst() const;

        template<typename T>
        ComponentStorage<T>* GetOrCreateStorage();

        void RemoveAllComponents(Entity entity);
        void UpdateHierarchyOnDestroy(Entity entity);
    };

    // --- Template definitions ---

    template<typename T>
    bool Scene::HasComponent(Entity entity) const
    {
        const auto* storage = GetStorageConst<T>();
        if (!storage)
        {
            return false;
        }
        return storage->Has(entity);
    }

    template<typename T>
    T* Scene::GetComponent(Entity entity)
    {
        auto* storage = GetStorage<T>();
        if (!storage)
        {
            return nullptr;
        }
        return storage->Get(entity);
    }

    template<typename T>
    const T* Scene::GetComponent(Entity entity) const
    {
        const auto* storage = GetStorageConst<T>();
        if (!storage)
        {
            return nullptr;
        }
        return storage->Get(entity);
    }

    template<typename T>
    void Scene::AddComponent(Entity entity, const T& component)
    {
        auto* storage = GetOrCreateStorage<T>();
        storage->Add(entity, component);
    }

    template<typename T>
    void Scene::RemoveComponent(Entity entity)
    {
        auto* storage = GetStorage<T>();
        if (!storage)
        {
            return;
        }
        storage->Remove(entity);
    }

    template<typename... Ts>
    void Scene::QueryInto(std::vector<Entity>& out) const
    {
        out.clear();

        if constexpr (sizeof...(Ts) == 0)
        {
            return;
        }
        else
        {
            std::tuple<const ComponentStorage<Ts>*...> storages{ GetStorageConst<Ts>()... };

            bool allValid = std::apply([](auto*... s)
                {
                    return ((s != nullptr) && ...);
                }, storages);

            if (!allValid)
            {
                return;
            }

            const auto* firstStorage = std::get<0>(storages);
            const auto& baseEntities = firstStorage->GetEntities();

            if constexpr (sizeof...(Ts) == 1)
            {
                out.assign(baseEntities.begin(), baseEntities.end());
            }
            else
            {
                [&]<std::size_t... Is>(std::index_sequence<Is...>)
                {
                    for (Entity e : baseEntities)
                    {
                        bool match = ((Is == 0 ? true : std::get<Is>(storages)->Has(e)) && ...);
                        if (match)
                        {
                            out.push_back(e);
                        }
                    }
                }(std::make_index_sequence<sizeof...(Ts)>{});
            }
        }
    }

    template<typename... Ts>
    std::vector<Entity> Scene::Query() const
    {
        std::vector<Entity> result;
        QueryInto<Ts...>(result);
        return result;
    }

    template<typename First, typename... Rest, typename Func>
    void Scene::Each(Func&& func)
    {
        auto* firstStorage = GetStorage<First>();
        if (!firstStorage)
        {
            return;
        }
        const auto& entities = firstStorage->GetEntities();
        auto& firstComponents = firstStorage->GetComponents();

        if constexpr (sizeof...(Rest) == 0)
        {
            for (std::size_t i = 0; i < entities.size(); ++i)
            {
                func(entities[i], firstComponents[i]);
            }
        }
        else
        {
            std::tuple<ComponentStorage<Rest>*...> restStorages{ GetStorage<Rest>()... };
            bool allValid = std::apply([](auto*... s)
                {
                    return ((s != nullptr) && ...);
                }, restStorages);
            if (!allValid)
            {
                return;
            }
            for (std::size_t i = 0; i < entities.size(); ++i)
            {
                Entity e = entities[i];
                std::tuple<Rest*...> ptrs{ std::get<ComponentStorage<Rest>*>(restStorages)->Get(e)... };
                if (std::apply([](auto*... p) { return ((p != nullptr) && ...); }, ptrs))
                {
                    std::apply([&](auto*... p) { func(e, firstComponents[i], *p...); }, ptrs);
                }
            }
        }
    }

    template<typename First, typename... Rest, typename Func>
    void Scene::Each(Func&& func) const
    {
        const auto* firstStorage = GetStorageConst<First>();
        if (!firstStorage)
        {
            return;
        }
        const auto& entities = firstStorage->GetEntities();
        const auto& firstComponents = firstStorage->GetComponents();

        if constexpr (sizeof...(Rest) == 0)
        {
            for (std::size_t i = 0; i < entities.size(); ++i)
            {
                func(entities[i], firstComponents[i]);
            }
        }
        else
        {
            std::tuple<const ComponentStorage<Rest>*...> restStorages{ GetStorageConst<Rest>()... };
            bool allValid = std::apply([](auto*... s)
                {
                    return ((s != nullptr) && ...);
                }, restStorages);
            if (!allValid)
            {
                return;
            }
            for (std::size_t i = 0; i < entities.size(); ++i)
            {
                Entity e = entities[i];
                std::tuple<const Rest*...> ptrs{ std::get<const ComponentStorage<Rest>*>(restStorages)->Get(e)... };
                if (std::apply([](auto*... p) { return ((p != nullptr) && ...); }, ptrs))
                {
                    std::apply([&](auto*... p) { func(e, firstComponents[i], *p...); }, ptrs);
                }
            }
        }
    }

    template<typename T>
    ComponentStorage<T>* Scene::GetStorage()
    {
        const std::size_t typeId = detail::ComponentTypeId<T>();
        if (typeId >= storages.size())
        {
            return nullptr;
        }
        return static_cast<ComponentStorage<T>*>(storages[typeId].get());
    }

    template<typename T>
    std::size_t Scene::GetComponentCount() const
    {
        const auto* storage = GetStorageConst<T>();
        return storage ? storage->GetEntities().size() : 0;
    }

    template<typename T>
    const ComponentStorage<T>* Scene::GetStorageConst() const
    {
        const std::size_t typeId = detail::ComponentTypeId<T>();
        if (typeId >= storages.size())
        {
            return nullptr;
        }
        return static_cast<const ComponentStorage<T>*>(storages[typeId].get());
    }

    template<typename T>
    ComponentStorage<T>* Scene::GetOrCreateStorage()
    {
        const std::size_t typeId = detail::ComponentTypeId<T>();
        if (typeId >= storages.size())
        {
            storages.resize(typeId + 1);
        }
        auto& slot = storages[typeId];
        if (!slot)
        {
            slot = std::make_unique<ComponentStorage<T>>();
        }
        return static_cast<ComponentStorage<T>*>(slot.get());
    }
}

namespace FRCBananaSim::Core::ECS
{
    using Core::Scene;
}