#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <iostream>
#include <fstream>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/common/resource_locator.h>
#include <tesseract/common/types.h>
#include <tesseract/common/unit_test_utils.h>
#include <tesseract/common/cereal_serialization.h>

std::size_t findSeparator(const std::string& str)
{
  const size_t pos_slash = str.find('/');
  const size_t pos_backslash = str.find('\\');

  if (pos_slash != std::string::npos && pos_backslash != std::string::npos)
    return std::min(pos_slash, pos_backslash);

  if (pos_slash != std::string::npos)
    return pos_slash;

  if (pos_backslash != std::string::npos)
    return pos_backslash;

  return std::string::npos;
}

/** @brief Resource locator implementation using a provided function to locate file resources */
class TestResourceLocator : public tesseract::common::ResourceLocator
{
public:
  using Ptr = std::shared_ptr<TestResourceLocator>;
  using ConstPtr = std::shared_ptr<const TestResourceLocator>;

  ~TestResourceLocator() override = default;

  tesseract::common::Resource::Ptr locateResource(const std::string& url) const override final
  {
    std::string mod_url = url;
    if (url.find("package://tesseract") == 0)
    {
      mod_url.erase(0, strlen("package://tesseract"));
      const size_t pos = findSeparator(mod_url);
      if (pos == std::string::npos)
        return nullptr;

      mod_url.erase(0, pos);

      std::filesystem::path file_path(__FILE__);
      std::string package_path = file_path.parent_path().parent_path().parent_path().string();

      if (package_path.empty())
        return nullptr;

      mod_url = package_path + mod_url;
    }

    if (!std::filesystem::path(mod_url).is_absolute())
      return nullptr;

    return std::make_shared<tesseract::common::SimpleLocatedResource>(
        url, mod_url, std::make_shared<TestResourceLocator>(*this));
  }
};

TEST(ResourceLocatorUnit, SimpleResourceLocatorUnit)  // NOLINT
{
  using namespace tesseract::common;
  std::filesystem::path file_path(__FILE__);
  std::filesystem::path package_path = file_path.parent_path().parent_path().parent_path();

  ResourceLocator::Ptr locator = std::make_shared<TestResourceLocator>();

  Resource::Ptr resource = locator->locateResource("package://tesseract/package.xml");
  EXPECT_TRUE(resource != nullptr);
  EXPECT_TRUE(resource->isFile());
  EXPECT_EQ(resource->getUrl(), "package://tesseract/package.xml");
  EXPECT_EQ(std::filesystem::path(resource->getFilePath()), (package_path / "package.xml"));
  EXPECT_FALSE(resource->getResourceContents().empty());
  EXPECT_TRUE(resource->getResourceContentStream() != nullptr);

  const std::string separator(1, std::filesystem::path::preferred_separator);
  Resource::Ptr sub_resource = resource->locateResource("colcon.pkg");
  EXPECT_TRUE(sub_resource != nullptr);
  EXPECT_TRUE(sub_resource->isFile());
  EXPECT_EQ(sub_resource->getUrl(), "package://tesseract" + separator + "colcon.pkg");
  EXPECT_EQ(std::filesystem::path(sub_resource->getFilePath()), (package_path / "colcon.pkg"));
  EXPECT_FALSE(sub_resource->getResourceContents().empty());
  EXPECT_TRUE(sub_resource->getResourceContentStream() != nullptr);

  tesseract::common::Resource::Ptr sub_resource_empty = sub_resource->locateResource("");
  EXPECT_TRUE(sub_resource_empty == nullptr);

  tesseract::common::Resource::Ptr resource_empty = locator->locateResource("");
  EXPECT_TRUE(resource_empty == nullptr);

  tesseract::common::Resource::Ptr resource_does_not_exist = locator->locateResource("package://tesseract/"
                                                                                     "does_not_exist.txt");
  EXPECT_TRUE(resource_does_not_exist != nullptr);
  EXPECT_TRUE(resource_does_not_exist->getResourceContents().empty());
  EXPECT_TRUE(resource_does_not_exist->getResourceContentStream() == nullptr);
}

TEST(ResourceLocatorUnit, GeneralResourceLocatorUnit1)  // NOLINT
{
  using namespace tesseract::common;
  std::filesystem::path package_path(TESSERACT_INSTALL_PREFIX);
  package_path.append("share/tesseract");

  ResourceLocator::Ptr locator = std::make_shared<GeneralResourceLocator>();

  Resource::Ptr resource = locator->locateResource("package://tesseract/package.xml");
  EXPECT_TRUE(resource != nullptr);
  EXPECT_TRUE(resource->isFile());
  EXPECT_EQ(resource->getUrl(), "package://tesseract/package.xml");
  EXPECT_EQ(std::filesystem::path(resource->getFilePath()), (package_path / "package.xml"));
  EXPECT_FALSE(resource->getResourceContents().empty());
  EXPECT_TRUE(resource->getResourceContentStream() != nullptr);

  const std::string separator(1, std::filesystem::path::preferred_separator);
  Resource::Ptr sub_resource = resource->locateResource("package.dsv");
  EXPECT_TRUE(sub_resource != nullptr);
  EXPECT_TRUE(sub_resource->isFile());
  EXPECT_EQ(sub_resource->getUrl(), "package://tesseract" + separator + "package.dsv");
  EXPECT_EQ(std::filesystem::path(sub_resource->getFilePath()), (package_path / "package.dsv"));
  EXPECT_FALSE(sub_resource->getResourceContents().empty());
  EXPECT_TRUE(sub_resource->getResourceContentStream() != nullptr);

  tesseract::common::Resource::Ptr sub_resource_empty = sub_resource->locateResource("");
  EXPECT_TRUE(sub_resource_empty == nullptr);

  tesseract::common::Resource::Ptr resource_empty = locator->locateResource("");
  EXPECT_TRUE(resource_empty == nullptr);

  tesseract::common::Resource::Ptr resource_does_not_exist = locator->locateResource("package://tesseract/"
                                                                                     "does_not_exist.txt");
  EXPECT_TRUE(resource_does_not_exist != nullptr);
  EXPECT_TRUE(resource_does_not_exist->getResourceContents().empty());
  EXPECT_TRUE(resource_does_not_exist->getResourceContentStream() == nullptr);
}

TEST(ResourceLocatorUnit, GeneralResourceLocatorUnit2)  // NOLINT
{
  using namespace tesseract::common;
  std::filesystem::path package_path(TESSERACT_INSTALL_PREFIX);
  package_path.append("share/tesseract");

  ResourceLocator::Ptr locator = std::make_shared<GeneralResourceLocator>();

  Resource::Ptr resource = locator->locateResource("package://tesseract/package.xml");
  EXPECT_TRUE(resource != nullptr);
  EXPECT_TRUE(resource->isFile());
  EXPECT_EQ(resource->getUrl(), "package://tesseract/package.xml");
  EXPECT_EQ(std::filesystem::path(resource->getFilePath()), (package_path / "package.xml"));
  EXPECT_FALSE(resource->getResourceContents().empty());
  EXPECT_TRUE(resource->getResourceContentStream() != nullptr);

  const std::string separator(1, std::filesystem::path::preferred_separator);
  Resource::Ptr sub_resource = resource->locateResource("package.dsv");
  EXPECT_TRUE(sub_resource != nullptr);
  EXPECT_TRUE(sub_resource->isFile());
  EXPECT_EQ(sub_resource->getUrl(), "package://tesseract" + separator + "package.dsv");
  EXPECT_EQ(std::filesystem::path(sub_resource->getFilePath()), (package_path / "package.dsv"));
  EXPECT_FALSE(sub_resource->getResourceContents().empty());
  EXPECT_TRUE(sub_resource->getResourceContentStream() != nullptr);

  tesseract::common::Resource::Ptr sub_resource_empty = sub_resource->locateResource("");
  EXPECT_TRUE(sub_resource_empty == nullptr);

  tesseract::common::Resource::Ptr resource_empty = locator->locateResource("");
  EXPECT_TRUE(resource_empty == nullptr);

  tesseract::common::Resource::Ptr resource_does_not_exist = locator->locateResource("package://tesseract/"
                                                                                     "does_not_exist.txt");
  EXPECT_TRUE(resource_does_not_exist != nullptr);
  EXPECT_TRUE(resource_does_not_exist->getResourceContents().empty());
  EXPECT_TRUE(resource_does_not_exist->getResourceContentStream() == nullptr);
}

TEST(ResourceLocatorUnit, ByteResourceUnit)  // NOLINT
{
  using namespace tesseract::common;
  std::filesystem::path file_path(__FILE__);
  std::filesystem::path package_path = file_path.parent_path().parent_path().parent_path();

  ResourceLocator::Ptr locator = std::make_shared<TestResourceLocator>();
  Resource::Ptr resource = locator->locateResource("package://tesseract/package.xml");

  auto byte_resource = std::make_shared<BytesResource>(
      "package://tesseract/package.xml", std::vector<uint8_t>({ 1, 2, 3, 4 }), resource);
  EXPECT_TRUE(byte_resource != nullptr);
  EXPECT_FALSE(byte_resource->isFile());
  EXPECT_EQ(byte_resource->getUrl(), "package://tesseract/package.xml");
  EXPECT_TRUE(byte_resource->getFilePath().empty());
  EXPECT_FALSE(byte_resource->getResourceContents().empty());
  EXPECT_TRUE(byte_resource->getResourceContentStream() != nullptr);

  const std::string separator(1, std::filesystem::path::preferred_separator);
  Resource::Ptr sub_resource = byte_resource->locateResource("colcon.pkg");
  EXPECT_TRUE(sub_resource != nullptr);
  EXPECT_TRUE(sub_resource->isFile());
  EXPECT_EQ(sub_resource->getUrl(), "package://tesseract" + separator + "colcon.pkg");
  EXPECT_EQ(std::filesystem::path(sub_resource->getFilePath()), (package_path / "colcon.pkg"));
  EXPECT_FALSE(sub_resource->getResourceContents().empty());
  EXPECT_TRUE(sub_resource->getResourceContentStream() != nullptr);

  tesseract::common::Resource::Ptr resource_empty = byte_resource->locateResource("");
  EXPECT_TRUE(resource_empty == nullptr);

  tesseract::common::Resource::Ptr resource_does_not_exist = byte_resource->locateResource("package://tesseract/"
                                                                                           "does_not_exist.txt");
  EXPECT_TRUE(resource_does_not_exist != nullptr);
  EXPECT_TRUE(resource_does_not_exist->getResourceContents().empty());
  EXPECT_TRUE(resource_does_not_exist->getResourceContentStream() == nullptr);
}

TEST(ResourceLocatorUnit, SimpleLocatedResourceSerializUnit)  // NOLINT
{
  using namespace tesseract::common;
  SimpleLocatedResource resource("url", "file_path");
  tesseract::common::testSerialization<SimpleLocatedResource>(resource, "SimpleLocatedResource");
}

TEST(ResourceLocatorUnit, BytesResourceSerializUnit)  // NOLINT
{
  using namespace tesseract::common;
  BytesResource resource("url", { 1, 2, 3, 4, 5 });
  tesseract::common::testSerialization<BytesResource>(resource, "BytesResource");
}

TEST(ResourceLocatorUnit, PolymorphicEqualityUnit)  // NOLINT
{
  using namespace tesseract::common;
  std::filesystem::path file_path(__FILE__);
  std::filesystem::path package_path = file_path.parent_path().parent_path().parent_path();

  // Locators with different package paths resolve package:// urls differently
  auto empty_locator = std::make_shared<GeneralResourceLocator>(std::vector<std::string>{});
  auto empty_locator_copy = std::make_shared<GeneralResourceLocator>(std::vector<std::string>{});
  auto package_locator = std::make_shared<GeneralResourceLocator>(std::vector<std::string>{});
  EXPECT_TRUE(package_locator->addPath(package_path));
  auto test_locator = std::make_shared<TestResourceLocator>();

  // Compare through the base class, as the resources do with their parent
  {
    const ResourceLocator::ConstPtr base_empty = empty_locator;
    const ResourceLocator::ConstPtr base_empty_copy = empty_locator_copy;
    const ResourceLocator::ConstPtr base_package = package_locator;
    const ResourceLocator::ConstPtr base_test = test_locator;

    EXPECT_TRUE(*base_empty == *base_empty_copy);
    EXPECT_FALSE(*base_empty != *base_empty_copy);
    EXPECT_FALSE(*base_empty == *base_package);
    EXPECT_TRUE(*base_empty != *base_package);

    // Locators of different types are never equal, in either order
    EXPECT_FALSE(*base_empty == *base_test);
    EXPECT_FALSE(*base_test == *base_empty);

    // A locator without state is equal to another of the same type
    EXPECT_TRUE(*base_test == TestResourceLocator());
  }

  // BytesResource compares its parent locator, not only whether it has one
  {
    const std::vector<uint8_t> bytes{ 1, 2, 3, 4 };
    const BytesResource with_empty("package://tesseract/package.xml", bytes, empty_locator);
    const BytesResource with_empty_copy("package://tesseract/package.xml", bytes, empty_locator_copy);
    const BytesResource with_package("package://tesseract/package.xml", bytes, package_locator);
    const BytesResource with_test("package://tesseract/package.xml", bytes, test_locator);
    const BytesResource without_parent("package://tesseract/package.xml", bytes);

    EXPECT_TRUE(with_empty == with_empty_copy);
    EXPECT_FALSE(with_empty == with_package);
    EXPECT_TRUE(with_empty != with_package);
    EXPECT_FALSE(with_empty == with_test);
    EXPECT_FALSE(with_empty == without_parent);
  }

  // SimpleLocatedResource compares its parent locator, not only whether it has one
  {
    const SimpleLocatedResource with_empty("package://tesseract/package.xml", "file_path", empty_locator);
    const SimpleLocatedResource with_empty_copy("package://tesseract/package.xml", "file_path", empty_locator_copy);
    const SimpleLocatedResource with_package("package://tesseract/package.xml", "file_path", package_locator);

    EXPECT_TRUE(with_empty == with_empty_copy);
    EXPECT_FALSE(with_empty == with_package);
    EXPECT_TRUE(with_empty != with_package);
  }

  // Resources of different types with the same url are not equal
  {
    const Resource::ConstPtr bytes_resource =
        std::make_shared<BytesResource>("package://tesseract/package.xml", std::vector<uint8_t>{ 1 });
    const Resource::ConstPtr file_resource =
        std::make_shared<SimpleLocatedResource>("package://tesseract/package.xml", "file_path");

    EXPECT_FALSE(*bytes_resource == *file_resource);
    EXPECT_FALSE(*file_resource == *bytes_resource);
    EXPECT_TRUE(pointersEqual(bytes_resource, bytes_resource));
  }
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);

  return RUN_ALL_TESTS();
}
